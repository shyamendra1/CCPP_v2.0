from .geodesy import Geodesy

from math import atan2, radians, cos, sin, asin, sqrt , degrees, acos, pi, tan

class GenerateTurn:

    def __init__(self):
        self.geo = Geodesy() 

    @staticmethod
    def arange_tracks(tracks, m):
        if not tracks:
            return []

        m = max(1, int(m))
        chunks = [tracks[i:i + m] for i in range(0, len(tracks), m)]

        if len(chunks) > 1 and len(chunks[-1]) < m:
            chunks[-2].extend(chunks[-1])
            chunks.pop()

        return chunks

    def flatturn(
        self,
        gcp_1,
        gcp_2,
        turning_radius,
        way,
        track_bearing=None,
        return_length=False
    ):
        endpoint_bearing = self.geo.angle(gcp_1, gcp_2)[0]

        if track_bearing is None:
            raise ValueError(
                "The current tractor travel bearing is required."
            )

        approach_bearing = track_bearing % 360

        side_sign = sin(
            radians(endpoint_bearing - approach_bearing)
        )

        side = 1 if side_sign >= 0 else -1

        center_bearing = (
            approach_bearing + side * 90
        ) % 360

        def radius_arc(center, radius, start, end, direction):
            start_angle = self.geo.angle(center, start)[0]
            end_angle = self.geo.angle(center, end)[0]
            
            if direction > 0:
                angle_delta = (end_angle - start_angle) % 360
            else:
                angle_delta = -((start_angle - end_angle) % 360)

            steps = max(4, int(abs(angle_delta) / 5) + 1)
            points = [start]
            for index in range(1, steps):
                angle = start_angle + angle_delta * index / steps
                points.append(self.geo.points(center, radius, angle))
            points.append(end)
            return points

        # The two tangent-circle centers face each other: F is offset from A
        # toward the next track and G is offset from C in the opposite way.
        c1 = self.geo.points(gcp_1, turning_radius, center_bearing)
        c2 = self.geo.points(gcp_2, turning_radius, center_bearing + 180)
        # For equal-radius circles, the external common tangent is parallel
        # to the line joining their centers. H and I are the two tangent
        # points on that line, so the middle segment is perpendicular to both
        # radii instead of forming a kink at either arc.
        center_line = self.geo.angle(c1, c2)[0]
        tangent_candidates = []
        for offset in (90, -90):
            radius_bearing = center_line + offset
            H_candidate = self.geo.points(c1, turning_radius, radius_bearing)
            I_candidate = self.geo.points(c2, turning_radius, radius_bearing)
            tangent_candidates.append((H_candidate, I_candidate, radius_bearing))

        def bearing_error(actual, expected):
            return abs((actual - expected + 180) % 360 - 180)

        tangent_scores = []
        for H_candidate, I_candidate, radius_bearing in tangent_candidates:
            middle_bearing = self.geo.angle(H_candidate, I_candidate)[0]
            arc_tangent = radius_bearing + side * 90
            tangent_scores.append(bearing_error(middle_bearing, arc_tangent))

        
        H, I, _ = tangent_candidates[0 if tangent_scores[0] <= tangent_scores[1] else 1]

        def arc_angle(center, start, end, direction):
            start_angle = self.geo.angle(center, start)[0]
            end_angle = self.geo.angle(center, end)[0]

            if direction > 0:
                delta = (end_angle - start_angle) % 360
            else:
                delta = (start_angle - end_angle) % 360

            return radians(delta)


        theta1 = arc_angle(c1, gcp_1, H, side)
        theta2 = arc_angle(c2, I, gcp_2, side)

        arc1_length = turning_radius * theta1
        arc2_length = turning_radius * theta2

        straight_length = self.geo.distancebet(H, I)

        total_turn_length = (
            arc1_length
            + straight_length
            + arc2_length
        )

        entry_arc = radius_arc(c1, turning_radius, gcp_1, H, side)
        exit_arc = radius_arc(c2, turning_radius, I, gcp_2, side)
        points = entry_arc + [I] + exit_arc[1:]

        if way != 1:
            return list(reversed(points))

        if return_length:
            return points, total_turn_length
        
        return points

    @staticmethod
    def _track_endpoints(track):
        """
        Normalize a coverage track to [start, end].
        """
        if track is None or len(track) < 2:
            return None
        return [list(track[0]), list(track[-1])]

    def arrange(self, tracks, application_width, turning_radius,
                tractor_wheelbase):
        
        normalized = [
            self._track_endpoints(track)
            for track in tracks
        ]
        normalized = [track for track in normalized if track is not None]

        if not normalized:
            return []

        reference_bearing = self.geo.angle(
            normalized[0][0], normalized[0][1]
        )[0]

        for track in normalized:
            bearing = self.geo.angle(track[0], track[1])[0]
            difference = (bearing - reference_bearing + 180) % 360 - 180
            if abs(difference) > 90:
                track.reverse()

        number_of_skips = (
            int(
                (2 * turning_radius + tractor_wheelbase)
                / application_width
            ) + 1
        )

        skip_factor = max(1, number_of_skips * 2 - 1)

        result = self.arange_tracks(
            normalized,
            skip_factor
        )

        arranged = []

        for count, group in enumerate(result):
            if len(group) % 2 == 0:
                k = len(group) // 2
            else:
                k = len(group) // 2 + 1

            for j in range(k):
                first = group[j]

                second_index = j + k
                if second_index >= len(group):
                    arranged.append(first)
                    continue

                arranged.append(first)
                arranged.append(group[second_index])

        return arranged

    def generate_turns(self, tracks, application_width, turning_radius,
                       tractor_wheelbase, reverse_last=False, boundary=None,
                       work_polygon=None):
        """Bounded local track-order repair; never skip or fabricate a turn.

        Preserve the original ordering when feasible. At an infeasible
        transition, explore nearby unvisited tracks with bounded backtracking.
        The original final track remains last for headland-entry compatibility.
        """
        if boundary is None or work_polygon is None:
            raise ValueError('Supply boundary and work_polygon to generate_turns')
        arranged=self.arrange(tracks,application_width,turning_radius,
                              tractor_wheelbase)
        if not arranged:
            return []
        field=[list(e[0]) for e in boundary]
        if len(field)>1 and self.geo.distancebet(field[0],field[-1])<.01:
            field.pop()
        inner=[list(p) for p in work_polygon]
        if len(inner)>1 and self.geo.distancebet(inner[0],inner[-1])<.01:
            inner.pop()
        if len(inner)<3:
            raise ValueError('Invalid protected working polygon')
        
        # Project locally to metres for exact convex segment clipping.
        
        
        '''
        
        To be removed as local conversion is not allowed
        
        '''


        from math import hypot
        lat0,lon0=inner[0]
        scale_y=self.geo.EARTH_RADIUS*pi/180
        scale_x=scale_y*cos(radians(lat0))
        def xy(p):return ((p[1]-lon0)*scale_x,(p[0]-lat0)*scale_y)
        vertices=[xy(p) for p in inner]
        area=sum(vertices[i][0]*vertices[(i+1)%len(vertices)][1]
                 -vertices[(i+1)%len(vertices)][0]*vertices[i][1]
                 for i in range(len(vertices)))
        sign=1 if area>0 else -1
        for i in range(len(vertices)):
            a,b,c=(vertices[(i+j)%len(vertices)] for j in (0,1,2))
            cross=(b[0]-a[0])*(c[1]-b[1])-(b[1]-a[1])*(c[0]-b[0])
            if sign*cross < -1e-5:
                raise ValueError('Local turn repair currently supports convex inner polygons only')
        edges=[]
        for a,b in zip(vertices,vertices[1:]+vertices[:1]):
            dx,dy=b[0]-a[0],b[1]-a[1]
            size=hypot(dx,dy)
            if size<1e-6:raise ValueError('Degenerate inner polygon')
            edges.append((a,dx,dy,size))

        def crosses_core(path):
            for p,q in zip(path,path[1:]):
                x0,y0=xy(p);x1,y1=xy(q)
                low,high=0.,1.
                for (ax,ay),dx,dy,size in edges:
                    f0=sign*(dx*(y0-ay)-dy*(x0-ax))/size
                    f1=sign*(dx*(y1-ay)-dy*(x1-ax))/size
                    slope=f1-f0
                    if abs(slope)<1e-10:
                        if f0<=.06:high=-1;break
                    else:
                        cut=(.06-f0)/slope
                        if slope>0:low=max(low,cut)
                        else:high=min(high,cut)
                    if high<=low:break
                if high>low+1e-8:return True
            return False
        def valid(path):
            if not path or len(path)<2 or crosses_core(path):return False
            return self.geo.footprint_valid(self.geo.densify(path,.45),
                                            field,application_width,
                                            application_width/2)
        oriented=[]
        for i,(a,b) in enumerate(arranged):
            oriented.append([list(a),list(b)] if i%2==0 else [list(b),list(a)])
        last=len(oriented)-1
        # Cache each oriented pair's validated connector; most candidates
        # are reused during limited backtracking.
        cache={}
        trials=[0]

        def connector(i,di,j,dj):
            key=(i,di,j,dj)
            if key in cache:return cache[key]
            trials[0]+=1
            a,b=oriented[i][::(-1 if di else 1)]
            c,d=oriented[j][::(-1 if dj else 1)]
            h0=self.geo.angle(a,b)[0]
            h1=self.geo.angle(c,d)[0]
            result=None
            # Keep the existing flatturn untouched, but accept only if
            # endpoint tangents and protected working area are valid.
            try:
                proposed=self.flatturn(b,c,turning_radius,1,h0)
                if valid(proposed):
                    t0=self.geo.angle(proposed[0],proposed[1])[0]
                    t1=self.geo.angle(proposed[-2],proposed[-1])[0]
                    if (abs(self.geo.difference(t0,h0))<=6 and
                        abs(self.geo.difference(t1,h1))<=6):
                        result=proposed
            except (ValueError,ZeroDivisionError,OverflowError):
                pass
            if result is None:
                direct=self.geo.distancebet(b,c)
                for mode,lengths in self.geo.dubins_options(b,h0,c,h1,turning_radius):
                    if sum(lengths)*turning_radius>direct+3*pi*turning_radius:
                        continue
                    path=self.geo.sample_dubins(b,h0,c,h1,turning_radius,
                                                mode,lengths,.35)
                    if valid(path):result=path;break
            cache[key]=result
            return result
        # Initial track and orientation are unchanged. Only local successors
        # are rearranged. The original final track is reserved until last.
        order=[(0,0)]
        paths=[]
        remaining=list(range(1,len(oriented)))
        max_trials=max(120,min(800,12*len(oriented)))

        def solve():
            if not remaining:return True
            if trials[0]>=max_trials:return False
            i,di=order[-1]
            if len(remaining)==1:
                candidates=[remaining[0]]
            else:
                candidates=[j for j in remaining[:5] if j!=last]
            # Preferred orientation first; flip only if needed.
            for j in candidates:
                if trials[0]>=max_trials:return False
                dirs=(int(reverse_last),) if j==last else (0,1)
                for dj in dirs:
                    turn=connector(i,di,j,dj)
                    if turn is None:continue
                    original_position=remaining.index(j)
                    remaining.remove(j)
                    order.append((j,dj));paths.append(turn)
                    if solve():return True
                    paths.pop();order.pop()
                    remaining.insert(original_position,j)
            return False
        if len(oriented)>1 and not solve():
            raise ValueError('No crossing-free route found within bounded local '
                             f'repair ({trials[0]} connector trials); '
                             'requires different track arrangement or turning area')
        self.last_turn_order=tuple(order)
        result=list(oriented[0])
        for (j,dj),turn in zip(order[1:],paths):
            a,b=oriented[j][::(-1 if dj else 1)]
            result.extend(turn[1:]);result.append(b)
        if len(order)!=len(oriented) or len(set(i for i,_ in order))!=len(oriented):
            raise ValueError('Track coverage invariant violated')
        return result
