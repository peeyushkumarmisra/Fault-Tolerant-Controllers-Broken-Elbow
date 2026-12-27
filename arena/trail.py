"""
trail.py
What:  Shapes drawn into the Gazebo window, so a run can be judged by eye: the wanted figure 8
       in blue, and at the snap the dead link's old line outside the safe ball, in yellow.
       The real hand and elbow paths are drawn by Gazebo's own Plot 3D tool (see gui.config).
Core:  to_world, old_line, turn_z_to, line_marker, tube_marker, marker_list, plot_3d_block
Shell: none
"""

import numpy as np

# r, g, b, a
WANTED_COLOUR = (0.15, 0.35, 1.0, 1.0)
OLD_LINE_COLOUR = (1.0, 0.85, 0.0, 0.45)
HAND_COLOUR = (1.0, 0.0, 0.0)
ELBOW_COLOUR = (1.0, 0.5, 0.0)
# how thick the yellow tube is drawn, m. Only for looks
TUBE_DIAMETER_M = 0.05
# Plot 3D: a new point every 1 cm, and the oldest points go after this many
TRACE_STEP_M = 0.01
TRACE_POINTS = 3000
# below this, a length counts as zero, m
TINY = 1e-9
# a line needs this many points
LINE_POINTS_MIN = 2


def to_world(points, place: dict) -> np.ndarray:
    """
    Purpose:    Moves points from an arm's own block frame into the world.
    Input:      points (n, 3) or (3,) m, as Arm.link2 gives them. place, one entry of
                arm_places: place_x m, place_y m, facing rad.
    Output:     ndarray, same shape, m in the world.
    Complexity: O(n).
    Hazards:    None.
    """
    turn = place["facing"]
    rotate = np.array(
        [[np.cos(turn), -np.sin(turn), 0.0], [np.sin(turn), np.cos(turn), 0.0], [0.0, 0.0, 1.0]]
    )
    block = np.array([place["place_x"], place["place_y"], 0.0])
    return np.asarray(points, dtype=float) @ rotate.T + block


def old_line(elbow0, hand0, shoulder, safe_radius: float):
    """
    Purpose:    The part of the dead link's old line to draw. It starts at the old hand, runs back
                through the old elbow, and stops at the safe ball around the shoulder. The
                benchmark, scores.worst_stray, checks a full link length instead.
    Input:      elbow0, hand0 (3,) m at the snap. shoulder (3,) m. safe_radius m.
    Output:     (start, end), both (3,) m, or None if the old hand was already safe.
    Complexity: O(1).
    Hazards:    ValueError if the elbow and hand are in the same place.
    """
    elbow0, hand0, shoulder = (np.asarray(p, dtype=float) for p in (elbow0, hand0, shoulder))
    length = np.linalg.norm(elbow0 - hand0)
    # CONTRACT
    if length < TINY:
        raise ValueError("elbow and hand can't be in the same place")
    if np.linalg.norm(hand0 - shoulder) <= safe_radius:
        return None
    along = (elbow0 - hand0) / length
    # walk s along the line: |hand0 + s along - shoulder| = safe_radius, first hit
    offset = hand0 - shoulder
    middle = -offset @ along
    inside = middle**2 - (offset @ offset - safe_radius**2)
    reach = middle - np.sqrt(inside) if inside >= 0 and middle > 0 else max(middle, length)
    return hand0, hand0 + reach * along


def turn_z_to(direction) -> tuple:
    """
    Purpose:    The turn that points the z axis along a direction. Gazebo's tube stands on z.
    Input:      direction (3,), any length above zero.
    Output:     (w, x, y, z) unit quaternion.
    Complexity: O(1).
    Hazards:    ValueError for a zero direction.
    """
    direction = np.asarray(direction, dtype=float)
    size = np.linalg.norm(direction)
    # CONTRACT
    if size < TINY:
        raise ValueError("direction must not be zero")
    direction = direction / size
    axis = np.cross([0.0, 0.0, 1.0], direction)
    sine, cosine = np.linalg.norm(axis), direction[2]
    # NEGATIVE SPACE: straight up needs no turn, straight down is half a turn about x
    if sine < TINY:
        return (1.0, 0.0, 0.0, 0.0) if cosine > 0 else (0.0, 1.0, 0.0, 0.0)
    half = np.arctan2(sine, cosine) / 2
    x, y, z = axis / sine * np.sin(half)
    return (float(np.cos(half)), float(x), float(y), float(z))


def _colour(rgba) -> str:
    """Purpose: a gz.msgs.Material in text, lit the same from every side."""
    r, g, b, a = rgba
    shade = f"{{ r: {r} g: {g} b: {b} a: {a} }}"
    return f"material {{ ambient {shade} diffuse {shade} emissive {shade} }}"


def line_marker(name: str, number: int, points, rgba) -> str:
    """
    Purpose:    One line through many points, as gz.msgs.Marker text.
    Input:      name, the group. number, unique in the group. points (n, 3) m. rgba.
    Output:     str.
    Complexity: O(n).
    Hazards:    ValueError for fewer than two points.
    """
    points = np.asarray(points, dtype=float)
    # CONTRACT
    if len(points) < LINE_POINTS_MIN:
        raise ValueError("a line needs at least two points")
    dots = " ".join(f"point {{ x: {x:.5f} y: {y:.5f} z: {z:.5f} }}" for x, y, z in points)
    return f'action: ADD_MODIFY ns: "{name}" id: {number} type: LINE_STRIP {_colour(rgba)} {dots}'


def tube_marker(name: str, number: int, start, end, diameter: float, rgba) -> str:
    """
    Purpose:    A see-through tube from start to end, as gz.msgs.Marker text.
    Input:      name, the group. number, unique in the group. start, end (3,) m. diameter m.
    Output:     str.
    Complexity: O(1).
    Hazards:    ValueError if start and end are the same.
    """
    start, end = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
    w, x, y, z = turn_z_to(end - start)
    cx, cy, cz = (start + end) / 2
    pose = (
        f"pose {{ position {{ x: {cx:.5f} y: {cy:.5f} z: {cz:.5f} }} "
        f"orientation {{ w: {w:.6f} x: {x:.6f} y: {y:.6f} z: {z:.6f} }} }}"
    )
    # Gazebo's tube is 1 m wide and 1 m long before scaling
    length = np.linalg.norm(end - start)
    scale = f"scale {{ x: {diameter} y: {diameter} z: {length:.5f} }}"
    return (
        f'action: ADD_MODIFY ns: "{name}" id: {number} type: CYLINDER '
        f"{pose} {scale} {_colour(rgba)}"
    )


def marker_list(markers: list[str]) -> str:
    """
    Purpose:    Several markers in one gz.msgs.Marker_V, so one request draws them all.
    Input:      markers, texts from line_marker and tube_marker.
    Output:     str.
    Complexity: O(total length).
    Hazards:    None.
    """
    return " ".join(f"marker {{ {one} }}" for one in markers)


def plot_3d_block(title: str, link: str, offset_m: float, rgb) -> str:
    """
    Purpose:    One Gazebo Plot 3D panel for gui.config: it draws where a point on a link goes.
    Input:      title. link, scoped name such as "arm1_smc::link2". offset_m along the link's
                x axis. rgb.
    Output:     str, XML.
    Complexity: O(1).
    Hazards:    Gazebo merges fixed links into their parent, so name a moving link.
    """
    r, g, b = rgb
    return f"""
<plugin filename="Plot3D" name="{title}">
  <gz-gui>
    <title>{title}</title>
    <property type="string" key="state">docked_collapsed</property>
  </gz-gui>
  <entity_name>{link}</entity_name>
  <offset>{offset_m} 0 0</offset>
  <color>{r} {g} {b}</color>
  <minimum_distance>{TRACE_STEP_M}</minimum_distance>
  <maximum_points>{TRACE_POINTS}</maximum_points>
</plugin>
"""
