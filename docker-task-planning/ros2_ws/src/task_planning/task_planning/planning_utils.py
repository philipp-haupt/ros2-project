# Fixed bin centers and safe transit waypoints in the robot 'world' frame (see 06_projekt.pdf)
BIN_POSITIONS = {
    "red": (-0.40, 0.45),   # left_bin
    "blue": (0.40, 0.45),   # right_bin
}
WORKCELL_TRANSIT_POSITION = (0.0, 0.45)
HOME_POSITION = (-0.134, 0.25, 0.40)


def is_ignored(color, x, y, ignored_positions, radius):
    """Return True if a target of the same color is within 'radius' of an already processed position."""
    radius_squared = radius * radius
    return any(
        ignored_color == color
        and (x - ignored_x) ** 2 + (y - ignored_y) ** 2 <= radius_squared
        for ignored_color, ignored_x, ignored_y in ignored_positions
    )


def choose_candidate(detections, ignored_positions, ignore_radius):
    """Pick the closest non-ignored red or blue object to the robot base (0, 0)."""
    candidates = []
    for color in ("red", "blue"):
        for x, y, z in detections.get(color, []):
            if not is_ignored(color, x, y, ignored_positions, ignore_radius):
                # Squared planar distance to robot base avoids sqrt and prefers closer objects
                candidates.append((x * x + y * y, color, (x, y, z)))
    if not candidates:
        return None
    _, color, position = min(candidates)
    return color, position


def grasp_height(surface_z, surface_offset, minimum_height):
    """Lower TCP slightly below the measured top surface while keeping safe table clearance."""
    return max(minimum_height, surface_z - surface_offset)


def build_pick_steps(
    x,
    y,
    surface_z,
    approach_height,
    grasp_offset,
    minimum_grasp_height,
):
    """Create the action/service step sequence to open, approach, descend, and grasp."""
    approach_z = max(approach_height, surface_z + minimum_grasp_height)
    grasp_z = grasp_height(surface_z, grasp_offset, minimum_grasp_height)
    return [
        ("gripper", 0.085),
        ("move", (x, y, approach_z)),
        ("move", (x, y, grasp_z)),
        ("gripper", 0.0),
    ]


def build_place_steps(x, y, color, clearance_height, drop_height):
    """Create the safe step sequence to lift, transit, drop into the bin, and return home."""
    bin_x, bin_y = BIN_POSITIONS[color]
    transit_x, transit_y = WORKCELL_TRANSIT_POSITION
    return [
        ("move", (x, y, clearance_height)),          # Lift straight up from table
        ("move", (transit_x, transit_y, clearance_height)),  # Central waypoint for straight-line IK
        ("move", (bin_x, bin_y, clearance_height)),  # Move above target bin
        ("move", (bin_x, bin_y, drop_height)),       # Lower into bin opening
        ("gripper", 0.085),                          # Release object
        ("move", (bin_x, bin_y, clearance_height)),  # Lift straight up out of bin
        ("move", (transit_x, transit_y, clearance_height)),  # Return via central transit point
        ("move", HOME_POSITION),                     # Clear camera field of view
    ]


def build_retreat_steps(x, y, approach_height, clearance_height):
    """Create a safe return path to home pose when a grasp attempt caught nothing."""
    transit_x, transit_y = WORKCELL_TRANSIT_POSITION
    return [
        ("move", (x, y, approach_height)),
        ("move", (x, y, clearance_height)),
        ("move", (transit_x, transit_y, clearance_height)),
        ("move", HOME_POSITION),
    ]
