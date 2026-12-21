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
            "headland":headland
        }

       
        with open(self.savepath, "w") as file:
            json.dump(data, file, indent=4)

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
        cost_max = 0

        for heading in headings:

            try:

                headland_polygon, headland_pass = (
                    Headland.build_headland(
                        polygon,
                        heading,
                        Application_width,
                        turning_radius
                    )
                )

                cost = Geodesy.area_of(headland_polygon)

                if cost > cost_max:
                    cost_max = cost
                    
                    best_headland_polygon = headland_polygon
                    best_heading = heading
            except Exception as e:

                print(
                    f"Heading {heading} failed: {e}"
                )

                continue               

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

        #track with turns
        final_track = self.turns.generate_turns(
            tracks,
            Application_width,
            turning_radius,
            tractor_wheelbase
        )

        headland_parts = generate_headland_coverage(
            interior=final_track,
            boundary=gcp,
            width=Application_width,
            radius=turning_radius,
            wheelbase=tractor_wheelbase,
        )
        for segment in headland_parts:
            if not segment:
                continue
            if final_track and Geodesy.distancebet(final_track[-1], segment[0]) > 0.01:
                raise ValueError('Headland coverage is disconnected from interior path')
            final_track.extend(segment[1:] if final_track else segment)

        # path_length = sum(Geodesy.distancebet(a, b)
        #     for a, b in zip(final_track, final_track[1:]))


        # print(f'Path length = {path_length:.2f} m')
        print(f'No. of tracks: {len(tracks)}')

        return (
            final_track,
            h_gcpp,
            best_heading
        )