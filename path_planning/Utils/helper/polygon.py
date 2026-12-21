from math import atan2, radians, cos, sin, asin, sqrt , degrees, acos, pi, tan
from Utils.helper.geodesy import Geodesy

class Polygon:

    def __init__(self, vertices):
        self.vertices = vertices

    def edges(self):
        """
        Generator returning polygon edges.
        yields (start, end)
        """

        n = len(self.vertices)

        for i in range(n):
            yield (
                self.vertices[i],
                self.vertices[(i + 1) % n]
            )

    def intersect_track(self, point, heading):
        """
        Intersect an infinite track with the polygon.

        Parameters
        ----------
        point : [lat, lon]
            Point lying on the track.

        heading : degrees
            Track direction.

        Returns
        -------
        list
            Two intersection points.
        """

        intersections = []

        for edge_start, edge_end in self.edges():

            edge_heading = Geodesy.angle(
                edge_start,
                edge_end
            )[0]

            found = None


            for track_heading in (
                    heading,
                    (heading + 180) % 360):

                for edge_dir in (
                        edge_heading,
                        (edge_heading + 180) % 360):

                    try:

                        pt = Geodesy.intersection(
                            point[0],
                            point[1],
                            track_heading,

                            edge_start[0],
                            edge_start[1],
                            edge_dir
                        )

                        
                        d1 = Geodesy.distancebet(
                            edge_start,
                            pt
                        )

                        d2 = Geodesy.distancebet(
                            pt,
                            edge_end
                        )

                        edge_len = Geodesy.distancebet(
                            edge_start,
                            edge_end
                        )

                        #
                        # Allow 10 cm tolerance
                        #

                        if abs((d1 + d2) - edge_len) < 0.10:

                            found = pt
                            break

                    except ValueError:
                        pass

                if found is not None:
                    break

            if found is not None:

                duplicate = False

                for p in intersections:

                    if Geodesy.distancebet(
                            p,
                            found
                    ) < 0.05:

                        duplicate = True
                        break

                if not duplicate:
                    intersections.append(found)

        if len(intersections) < 2:
            return []

        # Select the two crossings spanning the full swath.
        max_distance = float("-inf")
        start = end = None

        for i in range(len(intersections)):
            for j in range(i + 1, len(intersections)):
                distance = Geodesy.distancebet(
                    intersections[i], intersections[j]
                )

                if distance > max_distance:
                    max_distance = distance
                    start, end = intersections[i], intersections[j]

        return [start, end]