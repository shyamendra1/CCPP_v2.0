from math import acos, ceil, hypot, atan2, radians, cos, sin, asin, sqrt, degrees, pi, tan
import math
import json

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
        R = Geodesy.EARTH_RADIUS
        
        # Create a local copy without modifying the input polygon
        vertices = polygon[:]

        if vertices[0] != vertices[-1]:
            vertices.append(vertices[0])

        n_vertices = len(vertices) - 1
        S = 0  

        for v in range(n_vertices):
            t1 = radians(vertices[v][0])
            t2 = radians(vertices[v+1][0])
            Δλ = radians(vertices[v+1][1] - vertices[v][1])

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

    # Legacy headland helpers used by headland_coverage_old.py.
    @staticmethod
    def mod(a):
        return a % (2*pi)


    @staticmethod
    def difference(a, b):
        return (a-b+180) % 360 - 180


    @staticmethod
    def area_sign(poly):
        return sum(poly[i][1]*poly[(i+1)%len(poly)][0] -
                   poly[(i+1)%len(poly)][1]*poly[i][0] for i in range(len(poly)))


    @staticmethod
    def inside(p, poly):
        lat, lon = p
        flag = False
        for a, b in zip(poly, poly[1:] + poly[:1]):
            if (a[0] > lat) != (b[0] > lat):
                if lon < a[1] + (lat-a[0])*(b[1]-a[1])/(b[0]-a[0]):
                    flag = not flag
        return flag


    @staticmethod
    def vec(p):
        a,b=map(radians,p)
        return (cos(a)*cos(b), cos(a)*sin(b), sin(a))


    @staticmethod
    def cross(a,b):
        return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


    @staticmethod
    def norm(a):
        n=sqrt(sum(v*v for v in a))
        if n < 1e-14:
            raise ValueError('Parallel or degenerate offset edges')
        return tuple(v/n for v in a)


    @staticmethod
    def _headland_intersection(a,b,c,d,near):
        n=Geodesy.norm(Geodesy.cross(Geodesy.norm(Geodesy.cross(Geodesy.vec(a),Geodesy.vec(b))), Geodesy.norm(Geodesy.cross(Geodesy.vec(c),Geodesy.vec(d)))))
        pts=[]
        for s in (1,-1):
            x,y,z=(s*v for v in n)
            pts.append([degrees(atan2(z,hypot(x,y))),degrees(atan2(y,x))])
        return min(pts,key=lambda p:Geodesy.distancebet(p,near))


    @staticmethod
    def offset_ring(poly, distance):
        n=len(poly)
        inward=-90 if Geodesy.area_sign(poly)>0 else 90
        edges=[]
        for i in range(n):
            a,b=poly[i],poly[(i+1)%n]
            bearing=Geodesy.angle(a,b)[0]+inward
            edges.append((Geodesy.points(a,distance,bearing),Geodesy.points(b,distance,bearing)))
        out=[Geodesy._headland_intersection(*edges[i-1],*edges[i],poly[i]) for i in range(n)]
        if any(not Geodesy.inside(p,poly) for p in out):
            raise ValueError('Offset leaves the field; concave or narrow field needs a polygon-offset planner')
        if Geodesy.area_sign(out)*Geodesy.area_sign(poly)<=0:
            raise ValueError('Offset polygon collapsed')
        return out


    @staticmethod
    def rounded_ring(poly, radius, step=0.35, with_edges=False):
        n=len(poly); tang=[]
        for i in range(n):
            prev,v,nxt=poly[i-1],poly[i],poly[(i+1)%n]
            incoming=Geodesy.angle(prev,v)[0]; outgoing=Geodesy.angle(v,nxt)[0]
            turn=Geodesy.difference(outgoing,incoming)
            if abs(turn)<0.01:
                tang.append((v,v,[],incoming,outgoing)); continue
            if abs(turn)>=175:
                raise ValueError('Headland corner too sharp for this fillet')
            trim=radius*tan(radians(abs(turn))/2)
            if trim >= min(Geodesy.distancebet(prev,v),Geodesy.distancebet(v,nxt))/2 - 0.02:
                raise ValueError('Insufficient edge length for minimum-radius corner')
            entry=Geodesy.points(v,trim,incoming+180)
            exit=Geodesy.points(v,trim,outgoing)
            side=1 if turn>0 else -1
            center=Geodesy.points(entry,radius,incoming+side*90)
            radial=Geodesy.angle(center,entry)[0]
            count=max(2,ceil(radius*radians(abs(turn))/step))
            arc=[Geodesy.points(center,radius,radial+side*abs(turn)*j/count)
                 for j in range(1,count)]
            tang.append((entry,exit,arc,incoming,outgoing))
        for i in range(n):
            if Geodesy.distancebet(tang[i][1],tang[(i+1)%n][0])<0.05:
                raise ValueError('Adjacent corner fillets overlap')
        # Entry at each vertex, arc, exit, then straight to next entry.
        out=[]; exits=[]; entries=[]
        for entry,exit,arc,_,_ in tang:
            entries.append(len(out))
            out.extend([entry]+arc+[exit])
            exits.append(len(out)-1)
        edges=[(exits[i],entries[(i+1)%n]) for i in range(n)]
        return (out,edges) if with_edges else out


    @staticmethod
    def dubins_options(start,heading,goal,goal_heading,radius):
        """Six analytic Dubins families; sample geodesically, not in projected XY."""
        d=Geodesy.distancebet(start,goal)/radius
        theta=radians(heading-Geodesy.angle(start,goal)[0])
        alpha=Geodesy.mod(-theta); beta=Geodesy.mod(radians(heading-goal_heading)-theta)
        sa,sb,ca,cb=sin(alpha),sin(beta),cos(alpha),cos(beta)
        cab=cos(alpha-beta)
        solutions=[]
        def add(mode,p2,t,p,q):
            if p2>=-1e-10:
                solutions.append((mode,(Geodesy.mod(t),sqrt(max(0,p2)) if p is None else p,Geodesy.mod(q))))
        x=2+d*d-2*cab+2*d*(sa-sb)
        if x>=0:
            tmp=atan2(cb-ca,d+sa-sb); add('LSL',x,-alpha+tmp,None,beta-tmp)
        x=2+d*d-2*cab+2*d*(sb-sa)
        if x>=0:
            tmp=atan2(ca-cb,d-sa+sb); add('RSR',x,alpha-tmp,None,-beta+tmp)
        x=-2+d*d+2*cab+2*d*(sa+sb)
        if x>=0:
            p=sqrt(x); tmp=atan2(-ca-cb,d+sa+sb)-atan2(-2,p)
            add('LSR',x,-alpha+tmp,p,-beta+tmp)
        x=-2+d*d+2*cab-2*d*(sa+sb)
        if x>=0:
            p=sqrt(x); tmp=atan2(ca+cb,d-sa-sb)-atan2(2,p)
            add('RSL',x,alpha-tmp,p,beta-tmp)
        x=(6-d*d+2*cab+2*d*(sa-sb))/8
        if abs(x)<=1:
            p=Geodesy.mod(2*pi-acos(x)); t=Geodesy.mod(alpha-atan2(ca-cb,d-sa+sb)+p/2)
            add('RLR',0,t,p,alpha-beta-t+p)
        x=(6-d*d+2*cab+2*d*(-sa+sb))/8
        if abs(x)<=1:
            p=Geodesy.mod(2*pi-acos(x)); t=Geodesy.mod(-alpha-atan2(ca-cb,d+sa-sb)+p/2)
            add('LRL',0,t,p,beta-alpha-t+p)
        return sorted(solutions,key=lambda x:sum(x[1]))


    @staticmethod
    def sample_dubins(start,heading,goal,goal_heading,radius,mode,lengths,step):
        path=[start]; p=start; h=heading
        for action,amount in zip(mode,lengths):
            if amount<1e-10: continue
            length=amount*radius
            count=max(1,ceil(length/step))
            origin=p; initial=h
            for j in range(1,count+1):
                q=amount*j/count
                if action=='S':
                    p=Geodesy.points(origin,q*radius,initial); h=initial
                else:
                    side=-1 if action=='L' else 1
                    center=Geodesy.points(origin,radius,initial+side*90)
                    p=Geodesy.points(center,radius,Geodesy.angle(center,origin)[0]+side*degrees(q))
                    h=(initial+side*degrees(q))%360
                path.append(p)
        if Geodesy.distancebet(p,goal)>0.15 or abs(Geodesy.difference(h,goal_heading))>1:
            return None
        path[-1]=goal
        return path


    @staticmethod
    def footprint_valid(path,boundary,width,vehicle_half_width,front=0,rear=0,step=0.35):
        """Check swept tractor/implement cross-sections, including front/rear overhang."""
        half=max(width/2,vehicle_half_width)
        for i,p in enumerate(path):
            a=path[max(0,i-1)]; b=path[min(len(path)-1,i+1)]
            if Geodesy.distancebet(a,b)<0.01: continue
            h=Geodesy.angle(a,b)[0]
            for longitudinal in (-rear,0,front):
                q=Geodesy.points(p,longitudinal,h)
                for lateral in (-half,0,half):
                    pt=Geodesy.points(q,lateral,h+90)
                    if not Geodesy.inside(pt,boundary): return False
        return True


    @staticmethod
    def distance_along(start, bearing, point):
        d=Geodesy.distancebet(start,point)
        return d*cos(radians(Geodesy.difference(Geodesy.angle(start,point)[0],bearing)))


    @staticmethod
    def point_on_edge(ring, edge, along):
        a,b=ring[edge[0]],ring[edge[1]]
        h=Geodesy.angle(a,b)[0]
        return Geodesy.points(a,along,h)


    @staticmethod
    def smooth_shift_length(lateral,radius):
        """Solve the forward run for a sinusoidal-curvature S at k_max=1/radius."""
        if lateral<=0:
            raise ValueError('Adjacent pass spacing must be positive')
        def displacement(length):
            n=max(48,ceil(length/.15)); ds=length/n
            heading=0.; sideways=0.
            for i in range(n):
                mid=(i+.5)*ds
                angle=length/(2*pi*radius)*(1-cos(2*pi*mid/length))
                heading+=ds*cos(angle)
                sideways+=ds*sin(angle)
            return sideways
        # Keep heading within 90 degrees of the side's forward direction.
        high=(pi*pi/2-.02)*radius
        if displacement(high)<lateral:
            raise ValueError('Headland pass spacing too large for monotone smooth S-shift')
        low=0.
        for _ in range(40):
            mid=(low+high)/2
            if displacement(mid)<lateral: low=mid
            else: high=mid
        return (low+high)/2


    @staticmethod
    def s_lane_change(start,heading,lateral,radius,side,step=0.20,length=None):
        """Continuous-curvature geodesic S: k(s)=side*sin(2*pi*s/L)/R.

        Heading and curvature are zero relative to the straight at both ends.
        """
        length=length or Geodesy.smooth_shift_length(lateral,radius)
        count=max(48,ceil(length/step)); ds=length/count
        points=[start]; pose=start
        for j in range(count):
            mid=(j+.5)*ds
            angle=length/(2*pi*radius)*(1-cos(2*pi*mid/length))
            pose=Geodesy.points(pose,ds,heading+side*degrees(angle))
            points.append(pose)
        return points


    @staticmethod
    def segment_of_ring(ring,edge,start,end,full=False):
        """Travel forward from start to end on the selected straight edge."""
        i,j=edge; n=len(ring)
        h=Geodesy.angle(ring[i],ring[j])[0]
        start_along=Geodesy.distance_along(ring[i],h,start)
        end_along=Geodesy.distance_along(ring[i],h,end)
        if start_along< -0.05 or end_along< -0.05:
            raise ValueError('Spiral seam falls outside straight side')
        if not full and start_along <= end_along + 0.05:
            raise ValueError('Spiral seam has insufficient working run')
        if full and Geodesy.distancebet(start,end)>0.03:
            raise ValueError('Outer-loop closure point mismatch')
        out=[start]
        k=j
        while True:
            out.append(ring[k]); k=(k+1)%n
            if k==i: break
        out.append(ring[i]); out.append(end)
        return out


    @staticmethod
    def densify(path,step=0.35):
        out=[path[0]]
        for a,b in zip(path,path[1:]):
            d=Geodesy.distancebet(a,b)
            if d<1e-5: continue
            h=Geodesy.angle(a,b)[0]; n=max(1,ceil(d/step))
            out.extend(Geodesy.points(a,d*j/n,h) for j in range(1,n))
            out.append(b)
        return out


    @staticmethod
    def start_connector(start,heading,goal,goal_heading,boundary,radius,width,
                        vehicle_half_width,front,rear):
        options=[]
        for mode,lengths in Geodesy.dubins_options(start,heading,goal,goal_heading,radius):
            # A full-circle-style CCC connector is never an acceptable entry to the spiral.
            if mode not in ('LSL','RSR','RSL','LSR'): continue

            if lengths[0]+lengths[2]>1.5*pi: continue
            pts=Geodesy.sample_dubins(start,heading,goal,goal_heading,radius,mode,lengths,.25)
            
            if pts and Geodesy.footprint_valid(pts,boundary,width,vehicle_half_width,front,rear):
                options.append((sum(lengths)*radius,pts))
        return min(options,key=lambda item:item[0]) if options else None

    @staticmethod
    def turn_region_valid(path, field, work_polygon, width, half_width=None,
                          front=0.0, rear=0.0, tolerance=0.08):
        """Validate a connector outside the convex interior working polygon.

        Touching the inner polygon boundary at track endpoints is allowed;
        entering its interior is not. Uses local metre coordinates and exact
        segment/convex-polygon clipping, so long straight chords cannot hide
        crossings between sparse path samples.
        """
        if len(path) < 2 or len(work_polygon) < 3:
            return False
        if not Geodesy.footprint_valid(Geodesy.densify(path, .4), field,
                                      width, (width/2 if half_width is None else half_width),
                                      front, rear):
            return False
        lat0, lon0 = work_polygon[0]
        scale_y = Geodesy.EARTH_RADIUS * pi / 180.0
        scale_x = scale_y * cos(radians(lat0))
        def xy(p):
            return ((p[1]-lon0)*scale_x, (p[0]-lat0)*scale_y)
        vertices = [xy(p) for p in work_polygon]
        area = sum(vertices[i][0]*vertices[(i+1)%len(vertices)][1]
                   - vertices[(i+1)%len(vertices)][0]*vertices[i][1]
                   for i in range(len(vertices)))
        orientation = 1 if area > 0 else -1
        edges=[]
        for a,b in zip(vertices,vertices[1:]+vertices[:1]):
            dx,dy=b[0]-a[0],b[1]-a[1]
            length=hypot(dx,dy)
            if length < 1e-6:
                return False
            edges.append((a,dx,dy,length))
        # Segment clipping: an interior crossing exists when a nonzero
        # parameter interval satisfies every convex half-plane strictly.
        for p,q in zip(path,path[1:]):
            x0,y0=xy(p);x1,y1=xy(q)
            lo,hi=0.0,1.0
            for (ax,ay),dx,dy,length in edges:
                f0=orientation*(dx*(y0-ay)-dy*(x0-ax))/length
                f1=orientation*(dx*(y1-ay)-dy*(x1-ax))/length
                slope=f1-f0
                if abs(slope)<1e-10:
                    if f0<=tolerance:
                        hi=-1.0
                        break
                else:
                    cut=(tolerance-f0)/slope
                    if slope>0:
                        lo=max(lo,cut)
                    else:
                        hi=min(hi,cut)
                if hi<=lo:
                    break
            if hi>lo+1e-8:
                return False
        return True
