"""Corner-integrated headland coverage. Convex fields, forward-only motion."""
from .geodesy import Geodesy as G


def _forward(ring, start_idx, start, end_idx, end, full=False):
    """Follow sampled rounded ring in its forward direction."""
    n=len(ring)
    out=[start]
    k=(start_idx+1)%n
    while k!=((end_idx+1)%n):
        out.append(ring[k]);k=(k+1)%n
        if len(out)>n+2: raise ValueError('Ring indexing error')
    out.append(end)
    return out


def _arc_heading(ring, idx):
    return G.angle(ring[(idx-1)%len(ring)],ring[(idx+1)%len(ring)])[0]


def _connect(start,heading,goal,goal_heading,radius,poly,width,half,front,rear,
             max_length=None,core=None):
    for mode,lengths in G.dubins_options(start,heading,goal,goal_heading,radius):
        distance=sum(lengths)*radius
        if max_length is not None and distance>max_length: continue
        path=G.sample_dubins(start,heading,goal,goal_heading,radius,mode,lengths,.25)
        if path is None: continue
        if not G.footprint_valid(path,poly,width,half,front,rear): continue
        if core is not None and any(G.inside(p,core) for p in path): continue
        return (distance,path)  # options are sorted by length
    return None


def _monotone_exit(path, core):
    """Once the vehicle leaves the interior core, it must not return."""
    left = False
    for point in path:
        if not G.inside(point, core):
            left = True
        elif left:
            return False
    return True


def _staged_entries(pose, heading, ring, edges, bridges, poly, core,
                    width, radius, half, front, rear, margin):
    """Fallback only: join H1 via a forward, heading-continuous waypoint.

    Every leg is a validated Dubins path. This changes only the H1 entry,
    not the ring traversal or corner-to-corner pass transitions.
    """
    candidates = []
    # Build feasible first legs once, rather than for every H1 target.
    stages = []
    for distance in (2*radius, 4*radius):
        for bearing_delta in (-90, -45, 0, 45, 90):
            stage = G.points(pose, distance, heading+bearing_delta)
            if not G.inside(stage, core):
                continue
            for heading_delta in (-45, 0, 45):
                stage_heading = (heading+heading_delta) % 360
                first = _connect(pose, heading, stage, stage_heading, radius,
                                 poly, width, half, front, rear)
                if first and _monotone_exit(first[1], core):
                    stages.append((first[0], stage, stage_heading, first[1]))
    stages.sort(key=lambda item: item[0])
    # Limit fallback work; prioritize nearby feasible forward poses.
    stages = stages[:8]
    for e, edge in enumerate(edges):
        corner = (e-1) % len(poly)
        if any(corner not in bridges[k] for k in bridges):
            continue
        a, b = ring[edge[0]], ring[edge[1]]
        h = G.angle(a, b)[0]
        length = G.distancebet(a, b)
        safe = max(1., front, rear)+margin
        for fraction in (.25, .5, .75):
            x = length*fraction
            if not safe < x < length-safe:
                continue
            goal = G.point_on_edge(ring, edge, x)
            for cost1, stage, stage_heading, first_path in stages:
                second = _connect(stage, stage_heading, goal, h, radius,
                                  poly, width, half, front, rear)
                if not second:
                    continue
                path = first_path+second[1][1:]
                if _monotone_exit(path, core):
                    candidates.append((cost1+second[0], e, corner, goal, path))
    return sorted(candidates, key=lambda c: c[0])[:1]


def _corridor_entries(pose, heading, ring, edges, bridges, poly, core,
                      width, radius, half, front, rear, margin):
    """Bounded two-leg geodesic search from the unchanged final pose.

    The first leg must leave the working core monotonically; the second
    leg stays outside it. No track reversal or changes to headland passes.
    """
    valid_edges=[]
    safe=max(1.,front,rear)+margin
    for e,edge in enumerate(edges):
        corner=(e-1)%len(poly)
        if any(corner not in bridges[k] for k in bridges):continue
        a,b=ring[edge[0]],ring[edge[1]]
        length=G.distancebet(a,b)
        if length<=2*safe:continue
        h=G.angle(a,b)[0]
        valid_edges.append((e,corner,edge,length,h))
    stages=[]
    # Candidate poses lie in the headland corridor, not in the core.
    # The ring itself is a known footprint-safe reference.
    for e,corner,edge,length,h in valid_edges:
        for f in (.2,.5,.8):
            stage=G.point_on_edge(ring,edge,length*f)
            for sh in (h,(h+90)%360,(h+180)%360,(h+270)%360):
                first=_connect(pose,heading,stage,sh,radius,poly,width,half,front,rear)
                if first and _monotone_exit(first[1],core):
                    stages.append((first[0],stage,sh,first[1]))
    stages.sort(key=lambda t:t[0])
    stages=stages[:12]
    best=None
    for e,corner,edge,length,h in valid_edges:
        for f in (.25,.5,.75):
            goal=G.point_on_edge(ring,edge,length*f)
            for cost,stage,sh,first_path in stages:
                if G.distancebet(stage,goal)<.1 and abs(G.difference(sh,h))<1:
                    second=(0.,[stage,goal])
                else:
                    second=_connect(stage,sh,goal,h,radius,poly,width,half,front,rear,
                                    core=core)
                if not second:continue
                path=first_path+second[1][1:]
                if not _monotone_exit(path,core):continue
                candidate=(cost+second[0],e,corner,goal,path)
                if best is None or candidate[0]<best[0]:best=candidate
    return [best] if best else []


def generate_headland_coverage(interior,boundary,width,radius,wheelbase,
                               vehicle_width=None,front_overhang=0,rear_overhang=0,
                               margin=.05):
    if len(interior)<2 or min(width,radius,wheelbase)<=0:
        raise ValueError('Invalid path or vehicle dimensions')
    if vehicle_width is not None and vehicle_width<=0: raise ValueError('Invalid vehicle width')
    if min(front_overhang,rear_overhang)<0: raise ValueError('Negative overhang')
    poly=[list(e[0]) for e in boundary]
    if len(poly)>1 and G.distancebet(poly[0],poly[-1])<.01: poly.pop()
    if len(poly)<3: raise ValueError('Invalid field boundary')
    sign=1 if G.area_sign(poly)>0 else -1
    for i in range(len(poly)):
        a,b,c=poly[i-1],poly[i],poly[(i+1)%len(poly)]
        if sign*G.difference(G.angle(b,c)[0],G.angle(a,b)[0])>.5:
            raise ValueError('Concave field requires topology-aware offset planning')
    half=(vehicle_width or width)/2
    depth=width+radius
    offsets=[]; off=max(width/2,half)+margin
    while off<=depth+width/2+1e-9:
        offsets.append(off);off+=width
    if len(offsets)<2: raise ValueError('At least two headland passes required')
    rings=[]
    for off in reversed(offsets):
        raw=G.offset_ring(poly,off)
        ring,edges=G.rounded_ring(raw,radius,with_edges=True)
        if not G.footprint_valid(G.densify(ring+[ring[0]]),poly,width,half,
                                 front_overhang,rear_overhang):
            raise ValueError('Headland loop exceeds field boundary')
        rings.append((ring,edges))
    pose=list(interior[-1])
    prev=next((p for p in reversed(interior[:-1]) if G.distancebet(p,pose)>.01),None)
    if prev is None: raise ValueError('Cannot determine final heading')
    heading=G.angle(prev,pose)[0]
    core=G.offset_ring(poly,depth+margin)
    n=len(rings)

    # Corner bridge: starts on the incoming straight of Hk and ends on the
    # outgoing straight of H(k+1). Unlike an S-lane change, the whole
    # heading change occurs while passing through the corner.
    bridges={}
    for k in range(n-1):
        bridges[k]={}
        src,src_edges=rings[k];dst,dst_edges=rings[k+1]
        for e in range(len(poly)):
            next_e=(e+1)%len(poly)
            si,sj=src_edges[e];di,dj=dst_edges[next_e]
            sh=G.angle(src[si],src[sj])[0]
            dh=G.angle(dst[di],dst[dj])[0]
            src_len=G.distancebet(src[si],src[sj])
            dst_len=G.distancebet(dst[di],dst[dj])
            safe=max(1.,front_overhang,rear_overhang)+margin
            choices=[]
            for back in (max(safe,2.),5.,10.):
                if back>=src_len-safe:continue
                start=G.point_on_edge(src,src_edges[e],src_len-back)
                for advance in (max(safe,2.),5.,10.):
                    if advance>=dst_len-safe:continue
                    goal=G.point_on_edge(dst,dst_edges[next_e],advance)
                    # Reject giant loops and connections through the work core.
                    direct=G.distancebet(start,goal)
                    limit=direct+3.5*radius+width
                    result=_connect(start,sh,goal,dh,radius,poly,width,half,
                                    front_overhang,rear_overhang,limit,core)
                    if result:
                        cost,path=result
                        choices.append((cost,back+advance,start,goal,path))
            if choices:
                _,_,start,goal,path=min(choices,key=lambda c:(c[0],c[1]))
                bridges[k][e]=(start,goal,path)

    # Entry H1, with heading-aligned targets on the straight sections.
    # Try all six Dubins families and dense targets, without the old
    # start_connector restriction on the sum of the turning arcs.
    entries=[]
    ring,edges=rings[0]
    for e,edge in enumerate(edges):
        # Bridge on preceding corner, so the initial H1 run is almost a lap.
        corner=(e-1)%len(poly)
        if any(corner not in bridges[k] for k in range(n-1)): continue
        a,b=ring[edge[0]],ring[edge[1]]
        h=G.angle(a,b)[0]
        length=G.distancebet(a,b)
        safe=max(1.,front_overhang,rear_overhang)+margin
        count=max(12,int(length/3))
        for j in range(1,count):
            x=length*j/count
            if not safe<x<length-safe:continue
            goal=G.point_on_edge(ring,edge,x)
            result=_connect(pose,heading,goal,h,radius,poly,width,half,
                            front_overhang,rear_overhang)
            if result is None:continue
            cost,path=result
            # Reject re-entering the interior work zone after leaving it.
            left=False;bad=False
            for pt in path:
                if not G.inside(pt,core):left=True
                elif left:bad=True;break
            if not bad:entries.append((cost,e,corner,goal,path))
        # Fallback: arrive on the H1 tangent through a staging point inside
        # the field, then drive straight onto H1. This permits a turn to be
        # completed before joining the pass, rather than demanding the turn
        # terminate exactly at the headland line.
        if not any(candidate[1]==e for candidate in entries):
            for f in (.25,.5,.75):
                x=length*f
                if not safe<x<length-safe:continue
                goal=G.point_on_edge(ring,edge,x)
                for lead in (2*radius,3*radius,4*radius):
                    stage=G.points(goal,lead,h+180)
                    if not G.inside(stage,core):continue
                    first=_connect(pose,heading,stage,h,radius,poly,width,half,
                                   front_overhang,rear_overhang)
                    if first is None:continue
                    straight=G.densify([stage,goal],.25)
                    if not G.footprint_valid(straight,poly,width,half,
                                             front_overhang,rear_overhang):continue
                    path=first[1]+straight[1:]
                    left=False;bad=False
                    for pt in path:
                        if not G.inside(pt,core):left=True
                        elif left:bad=True;break
                    if bad:continue
                    entries.append((first[0]+lead,e,corner,goal,path))
    if not entries:
        entries = _staged_entries(pose, heading, ring, edges, bridges, poly,
                                  core, width, radius, half,
                                  front_overhang, rear_overhang, margin)
    if not entries:
        entries=_corridor_entries(pose,heading,ring,edges,bridges,poly,core,
                                  width,radius,half,front_overhang,
                                  rear_overhang,margin)
    if not entries and not any(bridges[k] for k in bridges):
        raise ValueError('No feasible corner bridges between headland passes; '
                         'H1 entry search cannot solve this geometry')
    if not entries:
        raise ValueError('No forward-only, boundary-safe H1 entry for this final pose; '
                         'a different last-track exit or a reverse maneuver is required')
    _,entry_edge,corner,entry,connector=min(entries,key=lambda c:c[0])
    parts=[connector]
    # From the entry side, follow all remaining ring vertices until the
    # preceding corner, then turn across to the next ring within that corner.
    for k in range(n-1):
        ring,edges=rings[k]
        start,goal,bridge=bridges[k][corner]
        if k==0:
            i=edges[entry_edge][0]; j=edges[corner][0]
            route=[entry]
            idx=edges[entry_edge][1]
            while True:
                route.append(ring[idx])
                if idx==j:break
                idx=(idx+1)%len(ring)
            route.append(start)
        else:
            # Bridge arrives on the next edge after corner; take nearly
            # a complete lap to the incoming straight of the same corner.
            route=[entry]
            idx=edges[(corner+1)%len(poly)][1]
            end_idx=edges[corner][0]
            while True:
                route.append(ring[idx])
                if idx==end_idx:break
                idx=(idx+1)%len(ring)
            route.append(start)
        route=G.densify(route)
        if not G.footprint_valid(route,poly,width,half,front_overhang,rear_overhang):
            raise ValueError('Headland working pass exceeds boundary')
        parts.extend([route,bridge])
        entry=goal
    ring,edges=rings[-1]
    idx=edges[(corner+1)%len(poly)][1]
    end_idx=edges[(corner+1)%len(poly)][0]
    route=[entry]
    while True:
        route.append(ring[idx])
        if idx==end_idx:break
        idx=(idx+1)%len(ring)
    route.append(entry)
    route=G.densify(route)
    if not G.footprint_valid(route,poly,width,half,front_overhang,rear_overhang):
        raise ValueError('Outermost pass exceeds boundary')
    parts.append(route)
    for a,b in zip(parts,parts[1:]):
        if G.distancebet(a[-1],b[0])>.01:
            raise ValueError('Disconnected headland route')
    return parts
