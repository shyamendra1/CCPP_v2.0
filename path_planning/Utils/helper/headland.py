from .geodesy import Geodesy
from math import atan2, radians, cos, sin, asin, sqrt , degrees, acos, pi, tan, inf

class Headland:

    @staticmethod
    def signed_turn(prev, curr, nxt):
        """
        >0 : left turn
        <0 : right turn
        """
        x1 = curr[1] - prev[1]
        y1 = curr[0] - prev[0]

        x2 = nxt[1] - curr[1]
        y2 = nxt[0] - curr[0]

        return x1 * y2 - y1 * x2

    @staticmethod
    def polygon_clockwise(poly):
        area = 0
        for i in range(len(poly)):
            x1, y1 = poly[i][1], poly[i][0]
            x2, y2 = poly[(i + 1) % len(poly)][1], poly[(i + 1) % len(poly)][0]

            area += x1 * y2 - x2 * y1

        return area < 0


    def offset_edge(
        edge_start,
        edge_end,
        track_heading,
        width,
        turning_radius,
        clockwise
    ):
        edge_heading = Geodesy.angle(edge_start, edge_end)[0]

        if clockwise:
            normal = (edge_heading + 90.0) % 360.0
        else:
            normal = (edge_heading - 90.0) % 360.0

        # Treat headings as undirected orientations.
        # The result is always between 0 and 90 degrees.
        angle_difference = abs(track_heading - edge_heading) % 180.0
        delta_degrees = min(
            angle_difference,
            180.0 - angle_difference
        )

        theta = radians(delta_degrees)

        # Minimum clearance required everywhere.
        # base_offset = width / 2.0

        base_offset = width

        # angled_turn_offset = turning_radius * abs(sin(theta) + 1)

        angled_turn_offset = turning_radius

        offset = base_offset + angled_turn_offset

        flat_turn_offset = offset

        s = Geodesy.points(edge_start, offset, normal)
        e = Geodesy.points(edge_end, offset, normal)

        offseth = base_offset * abs(sin(theta))

        sh = Geodesy.points(edge_start, offseth, normal)
        eh = Geodesy.points(edge_end, offseth, normal)

        return (
            s,
            e,
            edge_heading,
            sh,
            eh,
            edge_heading,
            offset,
            flat_turn_offset,
            theta
        )

    
    @staticmethod
    def build_headland(polygon, track_heading, width, turning_radius):

        n = len(polygon)

        clockwise = Headland.polygon_clockwise(polygon)

        offset_edges = []
        headland_pass = []
        flat_turn_data = []

        for i in range(n):
            a = polygon[i]
            b = polygon[(i + 1) % n]

            h = Headland.offset_edge(
                a,
                b,
                track_heading,
                width,
                turning_radius,
                clockwise
            )

            offset_edges.append(h[:3])
            headland_pass.append(h[3:6])

            flat_turn_data.append({
                "vertex_index": i,
                "offset": h[6],
                "required_offset": h[7],
                "theta": h[8]
            })           

        failed_vertices = []

        for data in flat_turn_data:
            if data["offset"] < data["required_offset"]:
                failed_vertices.append(data)

        # if not failed_vertices:
        #     print("Flat turn possible")
        # else:
        #     print("Flat turn not possible")

        #     for data in failed_vertices:
        #         print(data)

        headland = []
        hpass =[]
        for i in range(n):

            prev = polygon[(i - 1) % n]
            curr = polygon[i]
            nxt  = polygon[(i + 1) % n]

            turn = Headland.signed_turn(prev, curr, nxt)

            if clockwise:
                convex = turn < 0
            else:
                convex = turn > 0

            prev_start, prev_end, prev_heading = offset_edges[(i - 1) % n]
            next_start, next_end, next_heading = offset_edges[i]


            pprev_start, pprev_end, pprev_heading = headland_pass[(i - 1) % n]
            pnext_start, pnext_end, pnext_heading = headland_pass[i]
            
            #
            # convex -> intersect
            #
            if convex:

                try:

                    pt = Geodesy.intersection(
                        prev_start[0],
                        prev_start[1],
                        prev_heading,

                        next_start[0],
                        next_start[1],
                        next_heading
                    )

                    headland.append(list(pt))
                except ValueError:

                    headland.append(prev_end)
                try:
                    ppt = Geodesy.intersection(
                        pprev_start[0],
                        pprev_start[1],
                        pprev_heading,

                        pnext_start[0],
                        pnext_start[1],
                        pnext_heading
                    )
                    
                    hpass.append(list(ppt))
                except ValueError:

                    hpass.append(pprev_end)                    
            #
            # concave -> Diverging intersection
            #
            else:

                pt = Geodesy.intersection_concave(
                        prev_end[0],
                        prev_end[1],
                        prev_heading,

                        next_start[0],
                        next_start[1],
                        next_heading,
                    )

                headland.append(list(pt["point"]))

                # Keep the headland pass aligned with the polygon vertices.
                # Concave corners need the same diverging-intersection handling.
                ppt = Geodesy.intersection_concave(
                    pprev_end[0],
                    pprev_end[1],
                    pprev_heading,
                    pnext_start[0],
                    pnext_start[1],
                    pnext_heading,
                )
                hpass.append(list(ppt["point"]))
                
        return headland, hpass