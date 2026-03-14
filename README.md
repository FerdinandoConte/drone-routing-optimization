# 🚁 Drone Routing Optimization — Column Generation + MIP

A Python solver for the **Drone Routing Problem (DRP)** applied to 3-D building inspection.  
Determines the optimal **base station location** and **minimum set of drone trips** to cover every waypoint while minimising total flight time under battery constraints.

Authors: **Alberto Balbinot** · **Jacopo Bellosi** · **Ferdinando Conte** — Università degli Studi di Padova

---

## 📌 Overview

Given a 3-D point cloud of a building (inspection waypoints) and a set of candidate ground-level base stations, the solver answers two questions:

1. **Where** should the drone base be deployed?
2. **Which trips** (each starting and ending at the base) cover all waypoints at minimum total time?

The system uses **Column Generation** to efficiently explore the exponential space of possible trips, combined with **Mixed-Integer Programming** (Set Cover) to select the optimal subset.

---

## 🏗️ Architecture

```
drone-routing-optimization/
├── main.py                     # CLI entry point (argparse, rich terminal output)
├── requirements.txt
├── data/
│   ├── building_1.csv          # 64 waypoints  (small building)
│   └── building_2.csv          # 696 waypoints (large building)
└── drone_routing/              # Python package
    ├── models.py               # Point and Trip dataclasses
    ├── utils.py                # Geometry, I/O, graph construction, problem config
    ├── generator.py            # Heuristic generators: Greedy, Random Walk, 2-opt
    ├── solver.py               # Column Generation loop + MIP master problem
    └── visualization.py        # Interactive 3-D Matplotlib plot
```

---

## 🔄 Solution Pipeline

Each run executes the following steps per base candidate:

```
1. Build Graph      ──▶  Dijkstra all-pairs shortest paths
2. Initial Pool     ──▶  Exhaustive single-point trips + greedy heuristics
3. CG Loop          ──▶  Solve LP relaxation (RMP) → extract dual values
                    ──▶  Price new columns (reduced-cost heuristic + 2-opt)
                    ──▶  Repeat until no improving column exists
4. Integer MIP      ──▶  Select minimum-cost cover from the column pool
5. Compare          ──▶  Keep best base across all candidates
```

### Physical model

| Parameter | Value |
|---|---|
| Max direct edge distance | 4 m (unconditional) · 11 m (2 axes within 0.5 m) |
| Horizontal speed | 1.5 m/s |
| Vertical speed | 1.0 m/s (ascent) · 2.0 m/s (descent) |
| Energy — horizontal | 10 J/m |
| Energy — ascent | 50 J/m |
| Energy — descent | 5 J/m |
| Battery (Building 1) | 1 h = 3 600 J |
| Battery (Building 2) | 6 h = 21 600 J |

---

## 🚀 Getting Started

### Prerequisites
- Python 3.9+
- pip

### 1. Clone the Repository
```bash
git clone https://github.com/FerdinandoConte/drone-routing-optimization.git
cd drone-routing-optimization
```

### 2. Install Dependencies
```bash
pip install -r requirements.txt
```

### 3. Run the Solver
```bash
# Building 1 (64 waypoints — fast)
python main.py data/building_1.csv

# Building 2 (696 waypoints — intensive)
python main.py data/building_2.csv

# Skip 3-D plot (headless / server)
python main.py data/building_1.csv --no-plot
```

### 4. Example Output

```
───────────────────────────────────────────────────────
  Drone Routing Problem – Column Generation Solver
───────────────────────────────────────────────────────
  Waypoints    : 64
  Entry points : 12
  Base cands.  : 42
  Battery cap. : 1 h (3600 J)
───────────────────────────────────────────────────────

  [ 1/42]  base (-8, -17)   →  time = 198.41
  [ 2/42]  base (-8, -16)   →  time = 201.17
          ...
  [21/42]  base (-3, -17)   →  time = 192.30  ← best

═══════════════════════════════════════════════════════
  OPTIMAL SOLUTION
───────────────────────────────────────────────────────
  Base location : (-3.0, -17.0, 0.0)
  Total time    : 192.30
  Trips used    : 8
  Solved in     : 214.3 s
═══════════════════════════════════════════════════════
```

---

## 📊 Algorithm Details

### Column Generation
Instead of solving the full MIP with all possible trips at once (exponential in size), Column Generation builds the trip pool iteratively:
- Solve the **LP relaxation** of the current pool → get dual (shadow) prices.
- Run a **pricing heuristic** to find trips with negative reduced cost (i.e., trips that could improve the objective).
- Add improving trips and repeat until no more exist → LP optimality proven for the relaxation.

### 2-opt Local Search
Every generated trip sequence is refined with a 2-opt local search to improve visiting order before evaluating feasibility.

### Set Cover (Integer MIP)
The final column pool is handed to a binary MIP (CBC solver via `python-mip`) to select the minimum-cost subset of trips covering all waypoints.

---

## 📄 License

MIT — free to use and adapt with attribution.

---

## 👥 Authors

**Alberto Balbinot · Jacopo Bellosi · Ferdinando Conte**  
[github.com/FerdinandoConte](https://github.com/FerdinandoConte)

This project was developed as a university group project for the course *Foundations of Operations Research* at the Università degli Studi di Padova.  
Refactored and professionalized for public release with the assistance of **[Antigravity](https://antigravity.dev)** (powered by **Google Gemini**), an AI coding agent by Google DeepMind.
