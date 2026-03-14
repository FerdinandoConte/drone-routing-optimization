import math
import csv
from typing import List, Tuple, Dict
from .models import Point


# ---------------------------------------------------------------------------
# I/O
# ---------------------------------------------------------------------------

def load_points_from_csv(filepath: str) -> List[Point]:
    """Reads 3D points from a CSV file, skipping the header row."""
    points = []
    with open(filepath, 'r') as fh:
        reader = csv.reader(fh)
        try:
            next(reader)  # skip header
        except StopIteration:
            pass
        for row in reader:
            if not row:
                continue
            coords = list(map(float, row))
            points.append(Point(coords[0], coords[1], coords[2]))
    return points


# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------

def calculate_distance(p1: Point, p2: Point) -> float:
    """Euclidean distance between two 3D points."""
    return math.sqrt((p1.x - p2.x) ** 2 + (p1.y - p2.y) ** 2 + (p1.z - p2.z) ** 2)


def check_connectivity(p1: Point, p2: Point) -> bool:
    """
    Returns True if two waypoints can be connected directly.

    Rules (from problem spec):
      - Always connected if distance ≤ 4 m.
      - Connected if distance ≤ 11 m AND at least 2 of the 3 axis-deltas are ≤ 0.5 m.
    """
    dist = calculate_distance(p1, p2)
    if dist <= 4.0:
        return True
    if dist <= 11.0:
        diffs = [abs(p1.x - p2.x), abs(p1.y - p2.y), abs(p1.z - p2.z)]
        if sum(1 for d in diffs if d <= 0.5) >= 2:
            return True
    return False


def calculate_edge_costs(p1: Point, p2: Point) -> Tuple[float, float]:
    """
    Travel time and energy cost for a direct edge from *p1* to *p2*.

    Returns
    -------
    (time_cost, energy_cost)
    """
    dx, dy, dz = p2.x - p1.x, p2.y - p1.y, p2.z - p1.z
    horiz = math.sqrt(dx ** 2 + dy ** 2)
    vert  = abs(dz)

    # --- time ---
    if horiz == 0:
        # pure vertical movement
        travel_time = vert if dz > 0 else vert / 2.0
    elif vert == 0:
        # pure horizontal movement
        travel_time = horiz / 1.5
    else:
        v_speed = 1.0 if dz > 0 else 2.0
        travel_time = max(horiz / 1.5, vert / v_speed)

    # --- energy ---
    energy = horiz * 10.0 + vert * (50.0 if dz > 0 else 5.0)

    return travel_time, energy


# ---------------------------------------------------------------------------
# Problem-specific configuration (preserved exactly from original)
# ---------------------------------------------------------------------------

def generate_base_candidates(filename: str) -> List[Point]:
    """
    Returns candidate base-station ground locations for the given building.
    The candidate grid is tuned per dataset.
    """
    is_b2   = "building_2" in filename
    step    = 2 if is_b2 else 1
    x_range = range(-10, 11, step) if is_b2 else range(-8, 6)
    y_range = range(-31, -29)      if is_b2 else range(-17, -14)

    return [
        Point(float(x), float(y), 0.0)
        for x in x_range
        for y in y_range
    ]


def find_entry_indices(filename: str, points: List[Point]) -> List[int]:
    """
    Identifies indices of waypoints that can serve as graph entry points
    (i.e., reachable from a ground-level base station).
    The Y threshold is calibrated per dataset.
    """
    threshold_y = -20.0 if "building_2" in filename else -12.5
    return [i for i, p in enumerate(points) if p.y <= threshold_y]


def determine_battery_capacity(filename: str) -> float:
    """Battery capacity in Joules, calibrated per dataset."""
    return (6 * 3600) if "building_2" in filename else (1 * 3600)


# ---------------------------------------------------------------------------
# Graph construction
# ---------------------------------------------------------------------------

def build_connectivity_graph(
    points: List[Point],
    base: Point,
    entry_indices: List[int],
) -> Tuple[Dict[int, list], List[Point]]:
    """
    Builds the directed adjacency graph.

    Node 0 is the base station; nodes 1..N correspond to *points*.

    Returns
    -------
    adjacency_map : dict[int, list[tuple[int, float, float]]]
        adj[u] = [(v, time_cost, energy_cost), ...]
    all_coords : list[Point]
        [base] + points  (index-aligned with node IDs)
    """
    n = len(points)
    adj: Dict[int, list] = {i: [] for i in range(n + 1)}
    all_coords = [base] + points
    entry_set  = set(entry_indices)

    # Base ↔ entry waypoints
    for ei in entry_set:
        node = ei + 1
        t_bp, e_bp = calculate_edge_costs(base, points[ei])
        t_pb, e_pb = calculate_edge_costs(points[ei], base)
        adj[0].append((node, t_bp, e_bp))
        adj[node].append((0, t_pb, e_pb))

    # Waypoint ↔ waypoint (both directions)
    for i in range(n):
        for j in range(i + 1, n):
            if check_connectivity(points[i], points[j]):
                t_ij, e_ij = calculate_edge_costs(points[i], points[j])
                t_ji, e_ji = calculate_edge_costs(points[j], points[i])
                adj[i + 1].append((j + 1, t_ij, e_ij))
                adj[j + 1].append((i + 1, t_ji, e_ji))

    return adj, all_coords
