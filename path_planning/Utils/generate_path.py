import json
from math import atan2, radians, cos, sin, asin, sqrt , degrees, acos, pi, tan
import math
from Utils.helper.geodesy import Geodesy
from Utils.helper.headland import Headland
from Utils.helper.generate_tracks import GenerateTracks
from Utils.helper.turn_generation import GenerateTurn
from Utils.helper.headland_coverage import generate_headland_coverage

class Path_plan:
    def __init__(self, gcp, save_path, Application_width,turning_radius,tractor_wheelbase, field_name):
        """
        :param gcp- gcp pooints of path or boundary
        """
        self.gcp = gcp
        self.savepath=save_path
        self.Application_width=Application_width
        self.turning_radius=turning_radius
        self.tractor_wheelbase=tractor_wheelbase
        self.turns = GenerateTurn()
        self.field_name = field_name
        self.planning_warnings = []

        
    def path(self):
        tp, headland, bearing = self.path_planning(
            self.gcp,
            self.Application_width,
            self.turning_radius,
            self.tractor_wheelbase,
            2
        )
        self.save_path(tp, headland)

        return tp, headland

    def save_path_txt(self, data):
        f = open(self.save_path, 'w')
        for item in data:
            f.write(str(item[0])+","+str(item[1])+"\r\n")
        f.close()
        # print("path data stored to file in data/path_points.txt")
    
    def save_path(self, path_points,headland):
        data = {
            "farm_boundary": self.gcp,
            "Application_width": self.Application_width,
            "Turning_radius":self.turning_radius,
            "Tractor_wheelbase": self.tractor_wheelbase,
            "path_points":path_points,
            "headland":headland,
            "planning_warnings":self.planning_warnings,
            "validated":not bool(self.planning_warnings)
        }

       
        with open(self.savepath, "w") as file:
            json.dump(data, file, indent=4)

    def _nominal_interior(self, tracks, width, radius, wheelbase, reverse_last):
        """Fallback interior route for display, using geodesic turn geometry."""
        G=Geodesy
        arranged=self.turns.arrange(tracks,width,radius,wheelbase)
        oriented=[]
        for i,(a,b) in enumerate(arranged):
            oriented.append([list(a),list(b)] if i%2==0 else [list(b),list(a)])
        if reverse_last and len(oriented)>1:oriented[-1].reverse()
        if not oriented:return []
        result=list(oriented[0])
        for i in range(len(oriented)-1):
            a,b=oriented[i];c,d=oriented[i+1]
            h0=G.angle(a,b)[0];h1=G.angle(c,d)[0]
            connector=None
            if reverse_last and i==len(oriented)-2:
                for mode,lengths in G.dubins_options(b,h0,c,h1,radius):
                    pts=G.sample_dubins(b,h0,c,h1,radius,mode,lengths,.35)
                    if pts:
                        connector=pts;break
            else:
                try:connector=self.turns.flatturn(b,c,radius,1,h0)
                except (ValueError,ZeroDivisionError,OverflowError):pass
            if not connector:
                self.planning_warnings.append(
                    f'Unvalidated direct connection between tracks {i} and {i+1}')
                connector=[b,c]
            result.extend(connector[1:]);result.append(d)
        return result

    #------------------------------------------------------------------------------------------LOC

    def path_planning(
        self,
        gcp,
        Application_width,
        turning_radius,
        tractor_wheelbase,
        bearing_override=None):
        polygon=[]
        for edge in gcp:
            polygon.append(edge[0])

        area_field = Geodesy.area_of(polygon) / 4047
        print(f'Area = {area_field:.3f} acre')
        
        headings = list(range(0, 180, 20))

        for i in range(len(polygon)):
            try:

                edge_bearing = Geodesy.angle(
                    polygon[i],
                    polygon[(i + 1) % len(polygon)]
                )[0]

                headings.append(edge_bearing)

            except Exception:
                pass

        best_headland_polygon = []
        best_heading = None
        cost_max = 0.0

        if len(polygon) > 1 and polygon[0] == polygon[-1]:
            polygon = polygon[:-1]

        for heading in headings:
            try:
                headland_polygon, headland_pass = Headland.build_headland(
                    polygon,
                    heading,
                    Application_width,
                    turning_radius
                )

                # Reject polygons that cannot define a valid area
                if len(headland_polygon) < 3:
                    print(
                        f"Heading {heading}: "
                        f"Invalid headland polygon "
                        f"({len(headland_polygon)} vertices)"
                    )
                    continue

                cost = abs(Geodesy.area_of(headland_polygon))

                # Reject zero-area or non-finite results
                if not math.isfinite(cost) or cost <= 0:
                    print(
                        f"Heading {heading}: "
                        f"Invalid polygon area = {cost}"
                    )
                    continue

                if cost > cost_max:
                    cost_max = cost
                    best_headland_polygon = headland_polygon
                    best_heading = heading

            except Exception as e:
                print(f"Heading {heading} failed: {e}")
                continue

        # Prevent passing an empty polygon to GenerateTracks
        if not best_headland_polygon:
            raise ValueError(
                "No valid inner headland polygon generated. "
                "Check inward offset, field geometry, "
                "and headland intersections."
            )            

        planner = GenerateTracks(
                    best_headland_polygon,
                    polygon,
                    Application_width,
                    best_heading
                )

        tracks = planner.generate_tracks()

        #print("Tracks:", tracks)
        h_gcpp = []

        if len(best_headland_polygon) > 1:

            for i in range(len(best_headland_polygon)):

                p1 = best_headland_polygon[i]
                p2 = best_headland_polygon[
                    (i + 1) % len(best_headland_polygon)
                ]

                h_gcpp.append([p1, p2])

        print(
            f"Selected heading: {best_heading}"
        )

        # Preserve the existing track order. Only the final track orientation
        # may change, and only if its incoming turn is forward/boundary safe.
        candidates = []
        failures = []
        for reverse_last in (False, True):
            if reverse_last and len(tracks) < 2:
                continue
            try:
                interior = self.turns.generate_turns(
                    tracks, Application_width, turning_radius, tractor_wheelbase,
                    reverse_last=reverse_last, boundary=gcp,
                    work_polygon=best_headland_polygon)
                
                headland_parts = generate_headland_coverage(
                    interior=interior, boundary=gcp, width=Application_width,
                    radius=turning_radius, wheelbase=tractor_wheelbase)
                
                # Compare the complete resulting path, including entry cost.
                path = list(interior)
                for segment in headland_parts:
                    if not segment:
                        continue
                    if path and Geodesy.distancebet(path[-1],segment[0]) > .01:
                        raise ValueError('Disconnected headland coverage')
                    path.extend(segment[1:] if path else segment)
                total = sum(Geodesy.distancebet(u,v)
                            for u,v in zip(path,path[1:]))
                candidates.append((total,reverse_last,path))
                # Common case: do not run a second complete headland search.
                if not reverse_last:
                    break
            except ValueError as exc:
                failures.append(f'{"reversed" if reverse_last else "original"} exit: {exc}')
        if not candidates:
            self.planning_warnings.append('No fully validated interior-to-headland route: '
                                          +'; '.join(failures))
            nominal_attempts=[]
            for reverse_nominal in (False,True):
                mark=len(self.planning_warnings)
                nominal=self._nominal_interior(tracks,Application_width,
                                               turning_radius,tractor_wheelbase,
                                               reverse_nominal)
                try:
                    parts=generate_headland_coverage(
                        interior=nominal,boundary=gcp,width=Application_width,
                        radius=turning_radius,wheelbase=tractor_wheelbase)
                    combined=list(nominal)
                    for segment in parts:
                        if not segment:continue
                        if Geodesy.distancebet(combined[-1],segment[0])>.01:
                            raise ValueError('Headland connection gap')
                        combined.extend(segment[1:])
                    nominal_attempts.append((True,reverse_nominal,combined,
                                             self.planning_warnings[mark:]))
                except ValueError as exc:
                    nominal_attempts.append((False,reverse_nominal,nominal,
                                             self.planning_warnings[mark:]+
                                             ['Headland incomplete: '+str(exc)]))
                del self.planning_warnings[mark:]
                if nominal_attempts[-1][0]:break
            complete,reversed_exit,final_track,warnings=next(
                (item for item in nominal_attempts if item[0]),nominal_attempts[0])
            self.planning_warnings.extend(warnings)
            if reversed_exit:self.planning_warnings.append(
                'Nominal final-track exit reversed to enable headland coverage')
            for warning in self.planning_warnings:
                print('WARNING - UNVALIDATED PATH:',warning)
        else:
            _,used_reverse,final_track = min(candidates,key=lambda c:c[0])
            print('Final track exit:', 'reversed' if used_reverse else 'original')
        # path_length = sum(Geodesy.distancebet(a, b)
        #     for a, b in zip(final_track, final_track[1:]))


        # print(f'Path length = {path_length:.2f} m')
        print(f'No. of tracks: {len(tracks)}')

        return (
            final_track,
            h_gcpp,
            best_heading
        )