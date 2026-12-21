from .polygon import Polygon
from .geodesy import Geodesy
from math import atan2, radians, cos, sin, asin, sqrt , degrees, acos, pi, tan

class GenerateTracks:

    def __init__(self, polygon, outer_polygon, implement_width, heading):

        self.polygon = Polygon(polygon)
        self.out_polygon = Polygon(outer_polygon)
        self.heading = heading
        self.width = implement_width

    def longest_edge(self):

        max_len = -1
        longest_start = None
        longest_end = None

        verts = self.out_polygon.vertices

        for i in range(len(verts)):

            p1 = verts[i]
            p2 = verts[(i + 1) % len(verts)]

            edge_len = Geodesy.distancebet(p1, p2)

            if edge_len > max_len:

                max_len = edge_len
                longest_start = p1
                longest_end = p2

        midpoint = Geodesy.midPoint(
            longest_start,
            longest_end
        )[1]

        edge_heading = Geodesy.angle(
            longest_start,
            longest_end
        )[0]

        offset_heading = (edge_heading + 90) % 360

        return (
            midpoint,
            edge_heading,
            offset_heading
        )
    
    def generate_tracks(self):

        if len(self.polygon.vertices) < 3:
            raise ValueError(
                "Track generation failed: Inner coverage polygon "
                f"has {len(self.polygon.vertices)} vertices. "
                "Check headland generation"
            )

        (
            midpoint,
            edge_heading,
            offset_heading
        ) = self.longest_edge()

        #
        # Measure polygon extents
        # along perpendicular axis.
        #
        projections = []

        for v in self.polygon.vertices:

            dist = Geodesy.distancebet(
                midpoint,
                v
            )

            bearing = Geodesy.angle(
                midpoint,
                v
            )[0]

            delta = radians(
                bearing - offset_heading
            )

            projection = dist * cos(delta)

            projections.append(projection)

        min_offset = min(projections)
        max_offset = max(projections)

        #
        # Store:
        # (offset_value, track)
        #
        track_data = []

        #
        # Center swath
        #
        center_pts = self.polygon.intersect_track(
            midpoint,
            edge_heading
        )


        if len(center_pts) == 2:
            track_data.append((0.0, center_pts))

        #
        # Positive direction
        #
        step = self.width

        while step <= max_offset + self.width:

            shifted_point = Geodesy.points(
                midpoint,
                step,
                offset_heading
            )

            pts = self.polygon.intersect_track(
                shifted_point,
                edge_heading
            )

            if len(pts) == 2:
                track_data.append((step, pts))

            step += self.width

        #
        # Negative direction
        #
        step = self.width

        while step <= abs(min_offset) + self.width:

            shifted_point = Geodesy.points(
                midpoint,
                step,
                (offset_heading + 180) % 360
            )

            pts = self.polygon.intersect_track(
                shifted_point,
                edge_heading
            )

            if len(pts) == 2:
                track_data.append((-step, pts))

            step += self.width

        #
        # Sort tracks spatially.
        #
        track_data.sort(
            key=lambda x: x[0]
        )

        tracks = [
            item[1]
            for item in track_data
        ]

        return tracks