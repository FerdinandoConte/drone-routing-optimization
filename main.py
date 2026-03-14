"""
Drone Routing Problem – main entry point.

Usage
-----
    python main.py data/building_1.csv
    python main.py data/building_2.csv
"""

import argparse
import os
import sys
import time

from drone_routing.utils import (
    load_points_from_csv,
    generate_base_candidates,
    find_entry_indices,
    determine_battery_capacity,
    build_connectivity_graph,
    calculate_edge_costs,
)
from drone_routing.solver import process_single_base_config
from drone_routing.visualization import visualize_results


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Drone Routing Problem solver (Column Generation + MIP).",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  python main.py data/building_1.csv
  python main.py data/building_2.csv
        """,
    )
    p.add_argument("input_csv", metavar="INPUT_CSV",
                   help="Path to the 3-column (X, Y, Z) waypoint CSV file.")
    p.add_argument("--no-plot", action="store_true",
                   help="Skip the 3-D visualisation (useful on headless systems).")
    return p.parse_args()


def main() -> None:
    args = parse_args()

    if not os.path.exists(args.input_csv):
        print(f"Error: file not found – '{args.input_csv}'")
        sys.exit(1)

    # --- Load & configure ---
    points       = load_points_from_csv(args.input_csv)
    base_cands   = generate_base_candidates(args.input_csv)
    entry_idx    = find_entry_indices(args.input_csv, points)
    battery_cap  = determine_battery_capacity(args.input_csv)

    print(f"{'─' * 55}")
    print(f"  Drone Routing Problem – Column Generation Solver")
    print(f"{'─' * 55}")
    print(f"  Waypoints    : {len(points)}")
    print(f"  Entry points : {len(entry_idx)}")
    print(f"  Base cands.  : {len(base_cands)}")
    print(f"  Battery cap. : {battery_cap / 3600:.0f} h ({battery_cap:.0f} J)")
    print(f"{'─' * 55}\n")

    # --- Evaluate every base candidate ---
    results = []
    start   = time.time()

    for i, base in enumerate(base_cands, 1):
        tag = f"({base.x:.0f}, {base.y:.0f})"
        print(f"  [{i:>2}/{len(base_cands)}]  base {tag:<16}", end="", flush=True)
        res = process_single_base_config(base, points, entry_idx, battery_cap)
        results.append(res)
        if res[1] < float("inf"):
            print(f"  →  time = {res[1]:.2f}")
        else:
            print("  →  infeasible")

    elapsed = time.time() - start

    # --- Report best ---
    best_base, best_time, best_paths = min(results, key=lambda r: r[1])

    print(f"\n{'═' * 55}")
    if best_time == float("inf"):
        print("  No feasible solution found.")
        sys.exit(1)

    print(f"  OPTIMAL SOLUTION")
    print(f"{'─' * 55}")
    print(f"  Base location : ({best_base.x:.1f}, {best_base.y:.1f}, {best_base.z:.1f})")
    print(f"  Total time    : {best_time:.2f}")
    print(f"  Trips used    : {len(best_paths)}")
    print(f"  Solved in     : {elapsed:.1f} s")
    print(f"{'─' * 55}")

    _, final_coords = build_connectivity_graph(points, best_base, entry_idx)

    for i, path in enumerate(best_paths, 1):
        energy = sum(
            calculate_edge_costs(final_coords[path[k]], final_coords[path[k + 1]])[1]
            for k in range(len(path) - 1)
        )
        print(f"  Trip {i:>2}: {' → '.join(map(str, path))}  |  energy = {energy:.1f} J")

    print(f"{'═' * 55}\n")

    if not args.no_plot:
        visualize_results(final_coords, best_paths)


if __name__ == "__main__":
    main()
