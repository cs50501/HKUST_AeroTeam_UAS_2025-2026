import math

# ──────────────────────────────────────────────
#  CONFIG — easy to update
# ──────────────────────────────────────────────
RADIUS_M = 20.0
METERS_PER_DEG_LAT = 111_139.0


# ──────────────────────────────────────────────
#  HELPERS
# ──────────────────────────────────────────────
def meters_per_deg_lon(lat_deg: float) -> float:
    return METERS_PER_DEG_LAT * math.cos(math.radians(lat_deg))


def bearing(p1: tuple, p2: tuple) -> float:
    """Flat-earth bearing in radians (CCW from East) from p1 to p2."""
    dlat = (p2[0] - p1[0]) * METERS_PER_DEG_LAT
    dlon = (p2[1] - p1[1]) * meters_per_deg_lon(p1[0])
    return math.atan2(dlat, dlon)


def offset_point(origin: tuple, angle_rad: float, dist_m: float) -> tuple:
    """Move dist_m metres from origin in direction angle_rad. Inherits altitude."""
    lat, lon, alt = origin
    dlat = dist_m * math.sin(angle_rad) / METERS_PER_DEG_LAT
    dlon = dist_m * math.cos(angle_rad) / meters_per_deg_lon(lat)
    return (lat + dlat, lon + dlon, alt)


def turn_sign(prev_wp: tuple, curr_wp: tuple, next_wp: tuple) -> int:
    """
    Returns +1 for right turn, -1 for left turn.
    Uses cross product of approach and departure vectors.
    """
    dlat_in  = (curr_wp[0] - prev_wp[0]) * METERS_PER_DEG_LAT
    dlon_in  = (curr_wp[1] - prev_wp[1]) * meters_per_deg_lon(prev_wp[0])
    dlat_out = (next_wp[0] - curr_wp[0]) * METERS_PER_DEG_LAT
    dlon_out = (next_wp[1] - curr_wp[1]) * meters_per_deg_lon(curr_wp[0])
    cross = dlon_in * dlat_out - dlat_in * dlon_out
    return 1 if cross < 0 else -1


# ──────────────────────────────────────────────
#  CORE ANGLE CALCULATOR
# ──────────────────────────────────────────────
def compute_arc_angles(prev_wp: tuple, curr_wp: tuple, next_wp: tuple) -> dict:
    """
    G1: perpendicular to the APPROACH segment (prev→curr), offset to turn side.
        This makes prev_WP→prev_G3 and curr_WP→curr_G1 parallel,
        forming a rectangle or bowtie with the four points.

    G3: perpendicular to the DEPARTURE segment (curr→next), offset to turn side.

    G2: bisects the arc between G1 and G3 (midpoint of the arc).

    Returns angles (radians, CCW from East) from curr_wp to each generated point.
    """
    b_approach  = bearing(prev_wp, curr_wp)   # direction arriving at curr_wp
    b_departure = bearing(curr_wp, next_wp)   # direction leaving  curr_wp

    sign = turn_sign(prev_wp, curr_wp, next_wp)  # +1 right, -1 left

    # G1 is perpendicular to the approach segment, on the turn side
    # i.e. rotated 90° from the approach bearing toward the inside of the turn
    g1_angle = b_approach + sign * math.pi / 2.0

    # G3 is perpendicular to the departure segment, on the turn side
    g3_angle = b_departure + sign * math.pi / 2.0

    # G2 bisects the arc: average of G1 and G3 angles (handle wrap-around)
    diff = (g3_angle - g1_angle + math.pi) % (2 * math.pi) - math.pi
    g2_angle = g1_angle + diff / 2.0

    turn_dir = 'right' if sign == 1 else 'left'
    raw_turn = b_approach - b_departure
    turn_deg = math.degrees((raw_turn + math.pi) % (2 * math.pi) - math.pi)

    return {
        'approach'  : b_approach,
        'departure' : b_departure,
        'g1_angle'  : g1_angle,
        'g2_angle'  : g2_angle,
        'g3_angle'  : g3_angle,
        'turn_dir'  : turn_dir,
        'turn_deg'  : turn_deg,
    }


# ──────────────────────────────────────────────
#  MAIN GENERATOR
# ──────────────────────────────────────────────
def generate_arc_waypoints(waypoints: list) -> list:
    """
    For every interior waypoint, produce 3 arc waypoints at RADIUS_M.
    First and last original waypoints are passed through unchanged.
    """
    result = [waypoints[0]]

    for i in range(1, len(waypoints) - 1):
        prev_wp = waypoints[i - 1]
        curr_wp = waypoints[i]
        next_wp = waypoints[i + 1]

        angles = compute_arc_angles(prev_wp, curr_wp, next_wp)

        g1 = offset_point(curr_wp, angles['g1_angle'], RADIUS_M)
        g2 = offset_point(curr_wp, angles['g2_angle'], RADIUS_M)
        g3 = offset_point(curr_wp, angles['g3_angle'], RADIUS_M)

        print(f"\n  Waypoint {i} ({curr_wp[0]:.4f}, {curr_wp[1]:.4f})")
        print(f"    Turn     : {angles['turn_dir']} ({angles['turn_deg']:+.1f}°)")
        print(f"    G1 angle : {math.degrees(angles['g1_angle']):.1f}°")
        print(f"    G2 angle : {math.degrees(angles['g2_angle']):.1f}°")
        print(f"    G3 angle : {math.degrees(angles['g3_angle']):.1f}°")

        result += [g1, g2, g3]

    result.append(waypoints[-1])
    return result


# ──────────────────────────────────────────────
#  INPUT
# ──────────────────────────────────────────────
def get_waypoints() -> list:
    n = int(input("How many waypoints? "))
    waypoints = []
    for i in range(n):
        print(f"\nWaypoint {i + 1}:")
        lat = float(input("  Latitude  : "))
        lon = float(input("  Longitude : "))
        alt = float(input("  Altitude (m): "))
        waypoints.append((lat, lon, alt))
    return waypoints


# ──────────────────────────────────────────────
#  ENTRY POINT
# ──────────────────────────────────────────────
def main():
    print("=== Waypoint Arc Generator ===")
    print(f"    Radius: {RADIUS_M} m\n")

    waypoints = get_waypoints()

    if len(waypoints) < 3:
        print("\nNeed at least 3 waypoints to generate arc bends.")
        return

    print("\n--- Generating arc waypoints ---")
    output = generate_arc_waypoints(waypoints)

    print("\n\n=== Final Waypoint List ===")
    print(f"{'#':<4} {'Latitude':>14} {'Longitude':>14} {'Alt(m)':>8}  Type")
    print("-" * 58)

    arc_wp = 0
    for i, wp in enumerate(output):
        if i == 0:
            label = "Original WP1"
        elif i == len(output) - 1:
            label = f"Original WP{arc_wp + 2}"
        elif (i - 1) % 3 == 0:
            arc_wp += 1
            label = f"Arc G1 (around WP{arc_wp + 1})"
        elif (i - 1) % 3 == 1:
            label = f"Arc G2 (around WP{arc_wp + 1})"
        else:
            label = f"Arc G3 (around WP{arc_wp + 1})"

        print(f"{i:<4} {wp[0]:>14.7f} {wp[1]:>14.7f} {wp[2]:>8.1f}  {label}")


if __name__ == "__main__":
    main()
