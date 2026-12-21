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

    def generate_turns(
        self,
        tracks,
        application_width,
        turning_radius,
        tractor_wheelbase,
        reverse_last=False,
        boundary=None
    ):
        """
        Arrange tracks, orient them in a snake pattern, and generate
        turns between the exit of one track and the entry of the next.
        """

        arranged = self.arrange(
            tracks,
            application_width,
            turning_radius,
            tractor_wheelbase
        )

        if not arranged:
            return []

        # First orient every track according to the required driving direction.
        oriented_tracks = []

        for i, track in enumerate(arranged):
            start, end = track

            if i % 2 == 0:
                oriented_tracks.append([start, end])
            else:
                oriented_tracks.append([end, start])
        if reverse_last and len(oriented_tracks) >= 2:
            oriented_tracks[-1].reverse()

        #print(oriented_tracks)

        final_track = []

        for i, current_track in enumerate(oriented_tracks):
            current_entry = current_track[0]
            current_exit = current_track[1]

            final_track.append(current_track)

            if i >= len(oriented_tracks) - 1:
                continue

            next_track = oriented_tracks[i + 1]
            next_entry = next_track[0]

            # Use the actual tractor travel direction.
            current_travel_bearing = self.geo.angle(
                current_entry,
                current_exit
            )[0]

            if reverse_last and i == len(oriented_tracks) - 2:
                if boundary is None:
                    raise ValueError('Boundary required for alternative last-track exit')
                polygon = [list(edge[0]) for edge in boundary]
                if len(polygon)>1 and self.geo.distancebet(polygon[0],polygon[-1])<.01:
                    polygon.pop()
                next_heading = self.geo.angle(next_track[0],next_track[1])[0]
                # Find the shortest feasible forward-only approach to reversed last track.
                connector = None
                for mode,lengths in self.geo.dubins_options(
                        current_exit,current_travel_bearing,next_entry,
                        next_heading,turning_radius):
                    path = self.geo.sample_dubins(current_exit,current_travel_bearing,
                        next_entry,next_heading,turning_radius,mode,lengths,.25)
                    if path and self.geo.footprint_valid(path,polygon,
                            application_width,application_width/2):
                        connector = path
                        break
                if connector is None:
                    raise ValueError('Reversed final track has no boundary-safe forward connector')
                final_track.append(connector[1:])
                continue
            try:
                turn = self.flatturn(
                    current_exit,
                    next_entry,
                    turning_radius,
                    1,
                    current_travel_bearing
                )

                if turn:
                    final_track.append(turn[1:])

            except Exception as exc:
                print(
                    f"Turn generation failed between tracks "
                    f"{i} and {i + 1}: {exc}"
                )

        #print(final_track)
        flat_track = []

        for segment in final_track:
            if not segment:
                continue

            flat_track.extend(segment)

        return flat_track