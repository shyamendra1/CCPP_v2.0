from math import atan2, radians, cos, sin, asin, sqrt, degrees, pi, tan
import math
import json
import geopandas as gpd
from shapely.geometry import Point, Polygon
from shapely.geometry.polygon import orient

class Geodesy:
    EARTH_RADIUS = 6378100  # meters

    @staticmethod
    def haversine(lat1, lon1, lat2, lon2):
        # Convert degrees to radians
        lat1, lon1, lat2, lon2 = map(radians, [lat1, lon1, lat2, lon2])
        dlat = lat2 - lat1
        dlon = lon2 - lon1

        a = sin(dlat / 2) ** 2 + cos(lat1) * cos(lat2) * sin(dlon / 2) ** 2
        c = 2 * asin(sqrt(a))
        return Geodesy.EARTH_RADIUS * c

    @staticmethod
    def angle(gcp_1, gcp_2):
        lat1, lon1 = map(radians, gcp_1)
        lat2, lon2 = map(radians, gcp_2)
        delta_lon = lon2 - lon1

        X = cos(lat2) * sin(delta_lon)
        Y = cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(delta_lon)

        beta = degrees(atan2(X, Y))
        final_bearing = (beta + 360) % 360 
        return final_bearing, beta

    @staticmethod
    def distancebet(gcp_1, gcp_2):
        return Geodesy.haversine(gcp_1[0], gcp_1[1], gcp_2[0], gcp_2[1])
    
    @staticmethod
    def cross_track_distance(p, a, b):
        

        d13 = Geodesy.haversine(a[0],a[1],p[0],p[1])/Geodesy.EARTH_RADIUS
        #print("dist",d13)
        theta13 = radians(Geodesy.angle(a, p)[0])
        theta12 = radians(Geodesy.angle(a, b)[0])
        #print("theta", theta13, theta12)
        return asin(sin(d13) * sin(theta13 - theta12)) * Geodesy.EARTH_RADIUS

    @staticmethod
    def points(gcp_1, dist, angle):
        lat1 = radians(gcp_1[0])
        lon1 = radians(gcp_1[1])
        bearing = radians(angle)
        angular_distance = dist / Geodesy.EARTH_RADIUS

        new_lat = asin(sin(lat1) * cos(angular_distance) +
                       cos(lat1) * sin(angular_distance) * cos(bearing))

        new_lon = lon1 + atan2(sin(bearing) * sin(angular_distance) * cos(lat1),
                               cos(angular_distance) - sin(lat1) * sin(new_lat))

        return [degrees(new_lat), degrees(new_lon)]

    @staticmethod
    def midPoint(gcp_1, gcp_2):
        lat1, lon1 = map(radians, gcp_1)
        lat2, lon2 = map(radians, gcp_2)

        dlon = lon2 - lon1
        Bx = cos(lat2) * cos(dlon)
        By = cos(lat2) * sin(dlon)

        lat_m = atan2(sin(lat1) + sin(lat2),
                      sqrt((cos(lat1) + Bx) ** 2 + By ** 2))
        lon_m = lon1 + atan2(By, cos(lat1) + Bx)

        midpoint = [degrees(lat_m), degrees(lon_m)]
        return [gcp_1, midpoint, gcp_2]

    @staticmethod
    def norm_180(angle):
        if angle > 180:
            angle = angle - 360
        if angle < -180:
            angle = angle+360
        
        return angle

    @staticmethod
    def diff_abs(angle1, angle2):
        diff = abs(angle1-angle2)
        actual = diff%360
        return actual
       
    @staticmethod
    def area_of(polygon):
        #polygon = [[28.43121088667339,77.33822388427893],[28.431220707811,77.33926098387042],[28.43170007818224,77.33949082494256],[28.43169024833912,77.33822381089942]]
        R = Geodesy.EARTH_RADIUS
        
        polygon.append(polygon[0])

        n_vertices = len(polygon) - 1
        #print(f"total sides {n_vertices}")
        S = 0  

        for v in range(n_vertices):
            t1 = radians(polygon[v][0])
            t2 = radians(polygon[v+1][0])
            Δλ = radians(polygon[v+1][1] - polygon[v][1])

            tan_1_2 = tan(t1 / 2)
            tan_2_2 = tan(t2 / 2)
            numerator = tan(Δλ / 2) * (tan_1_2 + tan_2_2)
            denominator = 1 + tan_1_2 * tan_2_2
            E = 2 * atan2(numerator, denominator)
            S += E

        A = abs(S * R * R)
        
        return A

    @staticmethod
    def _wrap_pi(angle):
        """Wrap angle to [-pi, pi]."""
        return (angle + math.pi) % (2 * math.pi) - math.pi

    @staticmethod
    def track_area(gcp, Application_width):
        total_dist=0
        
        for i in range(0, len(gcp)):
            
            try: 
                d=Geodesy.distancebet(gcp[i],gcp[i+1])
                total_dist+=d
                
            except:
                pass
        
        return total_dist* Application_width

    @classmethod
    def intersection(cls,
                     lat1_deg, lon1_deg, bearing1_deg,
                     lat2_deg, lon2_deg, bearing2_deg):
        """
        Computes the intersection of two geodesics defined by:
            Point 1 + initial bearing
            Point 2 + initial bearing

        Parameters
        ----------
        lat1_deg, lon1_deg : float
            First start point (degrees)

        bearing1_deg : float
            Initial bearing from first point (degrees)

        lat2_deg, lon2_deg : float
            Second start point (degrees)

        bearing2_deg : float
            Initial bearing from second point (degrees)

        Returns
        -------
        (lat_deg, lon_deg)

        Raises
        ------
        ValueError
            If the paths have infinite or ambiguous intersections.
        """

        φ1 = math.radians(lat1_deg)
        λ1 = math.radians(lon1_deg)
        θ13 = math.radians(bearing1_deg)

        φ2 = math.radians(lat2_deg)
        λ2 = math.radians(lon2_deg)
        θ23 = math.radians(bearing2_deg)

        Δφ = φ2 - φ1
        Δλ = λ2 - λ1

        δ12 = 2 * math.asin(math.sqrt(
            math.sin(Δφ / 2) ** 2 +
            math.cos(φ1) * math.cos(φ2) *
            math.sin(Δλ / 2) ** 2
        ))

        if δ12 == 0:
            raise ValueError("Start points are identical.")

        # Initial/final bearings between start points
        θa = math.acos(
            (math.sin(φ2) - math.sin(φ1) * math.cos(δ12)) /
            (math.sin(δ12) * math.cos(φ1))
        )

        θb = math.acos(
            (math.sin(φ1) - math.sin(φ2) * math.cos(δ12)) /
            (math.sin(δ12) * math.cos(φ2))
        )

        if math.sin(λ2 - λ1) > 0:
            θ12 = θa
            θ21 = 2 * math.pi - θb
        else:
            θ12 = 2 * math.pi - θa
            θ21 = θb

        α1 = cls._wrap_pi(θ13 - θ12)
        α2 = cls._wrap_pi(θ21 - θ23)

        # Infinite intersections - many solution 
        if abs(math.sin(α1)) < 1e-12 and abs(math.sin(α2)) < 1e-12:
            raise ValueError("Infinite intersections.")

        # Ambiguous intersection - no solution
        if math.sin(α1) * math.sin(α2) < 0:
            raise ValueError("Ambiguous intersection.")

        α3 = math.acos(
            -math.cos(α1) * math.cos(α2) +
            math.sin(α1) * math.sin(α2) * math.cos(δ12)
        )

        δ13 = math.atan2(
            math.sin(δ12) * math.sin(α1) * math.sin(α2),
            math.cos(α2) + math.cos(α1) * math.cos(α3)
        )

        φ3 = math.asin(
            math.sin(φ1) * math.cos(δ13) +
            math.cos(φ1) * math.sin(δ13) * math.cos(θ13)
        )

        Δλ13 = math.atan2(
            math.sin(θ13) * math.sin(δ13) * math.cos(φ1),
            math.cos(δ13) - math.sin(φ1) * math.sin(φ3)
        )

        λ3 = λ1 + Δλ13

        λ3 = (λ3 + 3 * math.pi) % (2 * math.pi) - math.pi

        return (
            math.degrees(φ3),
            math.degrees(λ3)
        )

    @staticmethod
    def simplify_from_file(coords, tolerance=0.000002):

        polygon = Polygon(coords)
        simplified_polygon = polygon.simplify(tolerance=tolerance, preserve_topology=True)
        #simplified_polygon = polygon.simplify(tolerance=0.000002, preserve_topology=True)
        simplified_polygon = orient(simplified_polygon, sign=-1.0)

        simplified_coords = list(simplified_polygon.exterior.coords)[:-1]
         
        return simplified_coords

    @staticmethod
    def verify_convex(gcpp):
        for i in range(0,len(gcpp)-1):
            angle_1 = Geodesy.norm_180(Geodesy.angle(gcpp[i-1],gcpp[i])[0])
            angle_2= Geodesy.norm_180(Geodesy.angle(gcpp[i],gcpp[i+1])[0])
            diff=Geodesy.norm_180(angle_1-angle_2)
            if diff>0:
                #print("concave edge found")
                return False
        return True


    @staticmethod
    def perpendicular_distance(point, start, end):
        if start == end:
            return math.dist(point, start)
        x0, y0 = point
        x1, y1 = start
        x2, y2 = end
        return abs((y2 - y1) * x0 - (x2 - x1) * y0 + x2 * y1 - y2 * x1) / math.hypot(x2 - x1, y2 - y1)
    
    @staticmethod
    def douglas_peucker(points, epsilon):
        
        if len(points) < 3:
            return points
        
        start, end = points[0], points[-1]
        max_dist = 0
        index = 0
        for i in range(1, len(points) - 1):
            dist = Geodesy.perpendicular_distance(points[i], start, end)
            if dist > max_dist:
                max_dist = dist
                index = i
        if max_dist > epsilon:
            left = Geodesy.douglas_peucker(points[:index+1], epsilon)
            right = Geodesy.douglas_peucker(points[index:], epsilon)
            return left[:-1] + right
        else:
            return [start, end]

    @staticmethod
    def simplify_polygon(polygon, epsilon):

        # remove duplicate closing point
        closed = polygon[0] == polygon[-1]

        if closed:
            pts = polygon[:-1]
        else:
            pts = polygon[:]

        simplified = Geodesy.douglas_peucker(pts, epsilon)

        if closed:
            simplified.append(simplified[0])

        return simplified

    EARTH_RADIUS_M = 6371008.8

    @staticmethod
    def _dot(a, b):
        return (
            a[0] * b[0]
            + a[1] * b[1]
            + a[2] * b[2]
        )

    @staticmethod
    def _cross(a, b):
        return (
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        )

    @classmethod
    def _norm(cls, vector):
        return math.sqrt(cls._dot(vector, vector))

    @classmethod
    def _normalize(cls, vector, tolerance=1e-15):
        length = cls._norm(vector)

        if length < tolerance:
            raise ValueError(
                "Cannot normalize a zero-length vector."
            )

        return (
            vector[0] / length,
            vector[1] / length,
            vector[2] / length,
        )

    @staticmethod
    def _point_vector(lat_rad, lon_rad):
        cos_lat = math.cos(lat_rad)

        return (
            cos_lat * math.cos(lon_rad),
            cos_lat * math.sin(lon_rad),
            math.sin(lat_rad),
        )

    @staticmethod
    def _bearing_tangent(lat_rad, lon_rad, bearing_rad):
        """
        Unit tangent at lat/lon in the supplied bearing direction.
        Bearing is clockwise from geographic north.
        """

        north = (
            -math.sin(lat_rad) * math.cos(lon_rad),
            -math.sin(lat_rad) * math.sin(lon_rad),
            math.cos(lat_rad),
        )

        east = (
            -math.sin(lon_rad),
            math.cos(lon_rad),
            0.0,
        )

        tangent = (
            math.cos(bearing_rad) * north[0]
            + math.sin(bearing_rad) * east[0],

            math.cos(bearing_rad) * north[1]
            + math.sin(bearing_rad) * east[1],

            math.cos(bearing_rad) * north[2]
            + math.sin(bearing_rad) * east[2],
        )

        return tangent

    @classmethod
    def _angular_distance_vectors(cls, vector1, vector2):
        """
        Central angle between two spherical unit vectors.
        atan2 is more stable than acos near zero distance.
        """

        cross_length = cls._norm(cls._cross(vector1, vector2))
        dot_value = cls._dot(vector1, vector2)

        return math.atan2(cross_length, dot_value)

    @classmethod
    def _signed_geodesic_angle(
        cls,
        start_vector,
        tangent_vector,
        candidate_vector,
    ):
        """
        Signed angular travel along the great circle.

        Positive: candidate is forward from the supplied bearing.
        Negative: candidate is behind the supplied bearing.

        Result lies in [-pi, pi].
        """

        y = cls._dot(candidate_vector, tangent_vector)
        x = cls._dot(candidate_vector, start_vector)

        return math.atan2(y, x)

    @classmethod
    def intersection_concave(
        cls,
        lat1_deg,
        lon1_deg,
        bearing1_deg,
        lat2_deg,
        lon2_deg,
        bearing2_deg,
        tolerance=1e-12,
    ):
        """
        Finds the geographically local intersection of two complete
        spherical geodesics.

        This method is suitable when offset geodesic rays diverge at a
        concave vertex. It allows intersection by extending either or
        both paths, but rejects the antipodal intersection by selecting
        the candidate closest to the two start points.

        Parameters
        ----------
        lat1_deg, lon1_deg : float
            First geodesic start point in degrees.

        bearing1_deg : float
            Initial bearing of the first geodesic in degrees.

        lat2_deg, lon2_deg : float
            Second geodesic start point in degrees.

        bearing2_deg : float
            Initial bearing of the second geodesic in degrees.

        tolerance : float
            Numerical tolerance.

        Returns
        -------
        dict
            {
                "point": (latitude_deg, longitude_deg),
                "distance1_m": distance from start 1,
                "distance2_m": distance from start 2,
                "signed_distance1_m": signed travel along geodesic 1,
                "signed_distance2_m": signed travel along geodesic 2,
                "direction1": "forward" or "backward",
                "direction2": "forward" or "backward"
            }

        Raises
        ------
        ValueError
            If the great circles are coincident, degenerate, nearly
            identical, or the local intersection is too far away.
        """

        phi1 = math.radians(lat1_deg)
        lambda1 = math.radians(lon1_deg)
        theta1 = math.radians(bearing1_deg)

        phi2 = math.radians(lat2_deg)
        lambda2 = math.radians(lon2_deg)
        theta2 = math.radians(bearing2_deg)

        point1 = cls._point_vector(phi1, lambda1)
        point2 = cls._point_vector(phi2, lambda2)

        tangent1 = cls._bearing_tangent(
            phi1,
            lambda1,
            theta1,
        )

        tangent2 = cls._bearing_tangent(
            phi2,
            lambda2,
            theta2,
        )

        tangent1 = cls._normalize(tangent1)
        tangent2 = cls._normalize(tangent2)

        # A great-circle plane passes through the Earth's center.
        # point x tangent gives its oriented plane normal.
        normal1 = cls._cross(point1, tangent1)
        normal2 = cls._cross(point2, tangent2)

        normal1 = cls._normalize(normal1)
        normal2 = cls._normalize(normal2)

        # Intersection line of the two great-circle planes.
        intersection_axis = cls._cross(normal1, normal2)
        axis_length = cls._norm(intersection_axis)

        if axis_length < tolerance:
            raise ValueError(
                "The geodesics are coincident or nearly coincident; "
                "there is no unique stable intersection."
            )

        candidate_a = cls._normalize(intersection_axis)

        candidate_b = (
            -candidate_a[0],
            -candidate_a[1],
            -candidate_a[2],
        )

        candidates = []

        for candidate in (candidate_a, candidate_b):

            angle1 = cls._angular_distance_vectors(
                point1,
                candidate,
            )

            angle2 = cls._angular_distance_vectors(
                point2,
                candidate,
            )

            signed_angle1 = cls._signed_geodesic_angle(
                point1,
                tangent1,
                candidate,
            )

            signed_angle2 = cls._signed_geodesic_angle(
                point2,
                tangent2,
                candidate,
            )

            distance1_m = angle1 * cls.EARTH_RADIUS_M
            distance2_m = angle2 * cls.EARTH_RADIUS_M

            # Minimax score prevents a candidate close to only one
            # path start but extremely far from the other.
            score = max(distance1_m, distance2_m)

            candidates.append({
                "vector": candidate,
                "score": score,
                "distance1_m": distance1_m,
                "distance2_m": distance2_m,
                "signed_distance1_m": (
                    signed_angle1 * cls.EARTH_RADIUS_M
                ),
                "signed_distance2_m": (
                    signed_angle2 * cls.EARTH_RADIUS_M
                ),
            })

        # Choose the geographically local intersection rather than
        # deciding exclusively from forward/backward directions.
        selected = min(
            candidates,
            key=lambda item: item["score"],
        )

        candidate = selected["vector"]

        latitude_rad = math.atan2(
            candidate[2],
            math.hypot(candidate[0], candidate[1]),
        )

        longitude_rad = math.atan2(
            candidate[1],
            candidate[0],
        )

        longitude_rad = (
            longitude_rad + math.pi
        ) % (2.0 * math.pi) - math.pi

        selected["point"] = (
            math.degrees(latitude_rad),
            math.degrees(longitude_rad),
        )

        selected["direction1"] = (
            "forward"
            if selected["signed_distance1_m"] >= 0.0
            else "backward"
        )

        selected["direction2"] = (
            "forward"
            if selected["signed_distance2_m"] >= 0.0
            else "backward"
        )

        del selected["vector"]
        del selected["score"]

        return selected


                
                
                
                
                
                
                
                
                
                
                
                
                
                
                
                
                
                

