# Feste Behältermittelpunkte und sichere Transitwegpunkte im Roboterkoordinatensystem „world“ (siehe 06_projekt.pdf)
BIN_POSITIONS = {
    "red": (-0.40, 0.45),   # linker Behälter
    "blue": (0.40, 0.45),   # rechter Behälter
}
BIN_SLOT_OFFSETS = (
    (-0.07, -0.10),
    (0.07, -0.10),
    (-0.07, 0.10),
    (0.07, 0.10),
)
WORKCELL_TRANSIT_POSITION = (0.0, 0.45)
HOME_POSITION = (-0.134, 0.25, 0.40)


def is_ignored(color, x, y, ignored_positions, radius):
    """True zurückgeben, wenn ein Ziel gleicher Farbe innerhalb des Radius einer bereits verarbeiteten Position liegt."""
    radius_squared = radius * radius
    return any(
        ignored_color == color
        and (x - ignored_x) ** 2 + (y - ignored_y) ** 2 <= radius_squared
        for ignored_color, ignored_x, ignored_y in ignored_positions
    )


def choose_candidate(detections, ignored_positions, ignore_radius):
    """Das nächste nicht ignorierte rote oder blaue Objekt zur Roboterbasis (0, 0) auswählen."""
    candidates = []
    for color in ("red", "blue"):
        for x, y, z in detections.get(color, []):
            if not is_ignored(color, x, y, ignored_positions, ignore_radius):
                # Die quadrierte ebene Entfernung zur Roboterbasis vermeidet sqrt und bevorzugt nähere Objekte
                candidates.append((x * x + y * y, color, (x, y, z)))
    if not candidates:
        return None
    _, color, position = min(candidates)
    return color, position


def grasp_height(surface_z, surface_offset, minimum_height):
    """Den TCP leicht unter die gemessene Oberfläche absenken und dabei einen sicheren Tischabstand einhalten."""
    return max(minimum_height, surface_z - surface_offset)


def build_pick_steps(
    x,
    y,
    surface_z,
    approach_height,
    grasp_offset,
    minimum_grasp_height,
):
    """Die Schrittfolge aus Aktionen und Services zum Öffnen, Anfahren, Absenken und Greifen erstellen."""
    approach_z = max(approach_height, surface_z + minimum_grasp_height)
    grasp_z = grasp_height(surface_z, grasp_offset, minimum_grasp_height)
    return [
        ("gripper", 0.085),
        ("move", (x, y, approach_z)),
        ("move", (x, y, grasp_z)),
        ("gripper", 0.0),
    ]


def build_place_steps(
    x, y, color, clearance_height, drop_height, placement_index=0
):
    """Die sichere Schrittfolge zum Anheben, Transit, Ablegen im Behälter und Zurückfahren zur Ausgangsposition erstellen."""
    bin_x, bin_y = BIN_POSITIONS[color]
    slot_x, slot_y = BIN_SLOT_OFFSETS[placement_index % len(BIN_SLOT_OFFSETS)]
    drop_x = bin_x + slot_x
    drop_y = bin_y + slot_y
    transit_x, transit_y = WORKCELL_TRANSIT_POSITION
    return [
        ("move", (x, y, clearance_height)),          # Senkrecht vom Tisch anheben
        ("move", (transit_x, transit_y, clearance_height)),  # Zentralen Wegpunkt für geradlinige inverse Kinematik anfahren
        ("move", (drop_x, drop_y, clearance_height)),  # Über den nächsten Ablageplatz fahren
        ("move", (drop_x, drop_y, drop_height)),       # In die Behälteröffnung absenken
        ("gripper", 0.085),                          # Objekt freigeben
        ("move", (drop_x, drop_y, clearance_height)),  # Senkrecht aus dem Behälter anheben
        ("move", (transit_x, transit_y, clearance_height)),  # Über den zentralen Transitwegpunkt zurückfahren
        ("move", HOME_POSITION),                     # Kamerasichtfeld freigeben
    ]


def build_retreat_steps(x, y, approach_height, clearance_height):
    """Einen sicheren Rückweg zur Ausgangsposition erstellen, wenn der Greifversuch erfolglos war."""
    transit_x, transit_y = WORKCELL_TRANSIT_POSITION
    return [
        ("move", (x, y, approach_height)),
        ("move", (x, y, clearance_height)),
        ("move", (transit_x, transit_y, clearance_height)),
        ("move", HOME_POSITION),
    ]
