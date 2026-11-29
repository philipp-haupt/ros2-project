BIN_POSITIONS = {
    "red": (-0.4, 0.45),
    "blue": (0.4, 0.45),
}
WORKCELL_TRANSIT_POSITION = (0.0, 0.45)


def is_ignored(color, x, y, ignored_positions, radius):
    radius_squared = radius * radius
    return any(
        ignored_color == color
        and (x - ignored_x) ** 2 + (y - ignored_y) ** 2 <= radius_squared
        for ignored_color, ignored_x, ignored_y in ignored_positions
    )


def choose_candidate(detections, ignored_positions, ignore_radius):
    candidates = []
    for color in ("red", "blue"):
        for x, y, z in detections.get(color, []):
            if not is_ignored(color, x, y, ignored_positions, ignore_radius):
                candidates.append((x * x + y * y, color, (x, y, z)))
    if not candidates:
        return None
    _, color, position = min(candidates)
    return color, position


def grasp_height(surface_z, surface_offset, minimum_height):
    return max(minimum_height, surface_z - surface_offset)
