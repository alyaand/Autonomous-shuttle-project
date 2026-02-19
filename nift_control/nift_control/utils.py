import math
import numpy as np

# --- COORDINATE CONSTANTS ---
ORIGIN_LAT = 42.29892  # Latitude in degrees    (Grabbed from GMap, need to reset)
ORIGIN_LON = -83.69943 # Longitude in degrees
EARTH_RADIUS = 6378137.0 # WGS84 Radius in meters

def get_local_coords(lat: float, lon: float) -> tuple:
    """
    Converts LLA (Lat/Lon) to Local (x, y) meters relative to the ORIGIN.
    Returns: (x, y) where x is Easting and y is Northing in meters.
    """
    lat_rad = math.radians(lat)
    lon_rad = math.radians(lon)
    ref_lat_rad = math.radians(ORIGIN_LAT)
    ref_lon_rad = math.radians(ORIGIN_LON)

    # Equirectangular approximation (Small area Cartesian projection)
    x = (lon_rad - ref_lon_rad) * EARTH_RADIUS * math.cos(ref_lat_rad)
    y = (lat_rad - ref_lat_rad) * EARTH_RADIUS
    
    return x, y

def calculate_signed_cte(A: np.ndarray, B: np.ndarray, P: np.ndarray) -> tuple:
    """
    Computes signed perpendicular distance from point P to line AB.
    Returns: (cte, side, line_dist)
    Note: side > 0 usually means P is to the left of vector AB.
    """
    line_vec = B - A
    line_dist = np.linalg.norm(line_vec)
    
    if line_dist < 1e-6:
        return 0.0, 0.0, line_dist
    
    # 2D cross product (determinant) to find the signed distance
    # np.cross for 2D vectors returns a scalar
    cross_product = np.cross(line_vec, P - A)
    cte = np.abs(cross_product) / line_dist
    side = np.sign(cross_product)
    
    return cte, side, line_dist

def get_control_from_cte(cte: float, side: float) -> tuple:
    """
    Simple heuristic control logic mapping CTE to steering and velocity.
    Returns: (steering_angle_degrees, target_velocity_mps)
    """
    # Note: steering_angle uses 'side' to decide left/right correction
    if cte > 2.0:
        return 15.0 * side, 1.0
    elif cte > 0.5:
        return 8.0 * side, 3.0
    else:
        return 0.0, 5.0