# 3D Volumetric A* Path Planning in MATLAB

**Autonomous Vehicle Systems Course Project (ECEN 331 — Santa Clara University)**

An extension of Paul Premakumar's [2D A* Search for Path Planning Tutorial](https://www.mathworks.com/matlabcentral/fileexchange/26248-a-a-star-search-for-path-planning-tutorial?s_tid=srchtitle_support_results_12_Path+Planning) into a full **3D (x, y, z) volumetric navigation environment** in MATLAB. Designed to model multi-level vehicle routing—such as highway overpasses, ramps, and multi-story parking structures—this project upgrades 8-neighbor planar search to **26-neighbor volumetric search**, fixes a start-node visualization bug from the base tutorial, and benchmarks **3D Euclidean**, **3D Manhattan**, and **3D Frenet-Serret** distance heuristics.

---

## Key Upgrades: 2D Baseline vs. 3D System

| Feature | 2016 2D Baseline | 3D Volumetric System (This Repo) |
| :--- | :--- | :--- |
| **Coordinate Space** | 2D Plane (x, y) | 3D Volume (x, y, z) |
| **Environment Grid** | 10 × 10 (100 cells) | 6 × 6 × 6 (216 voxels) |
| **Obstacle Generation** | Interactive `ginput` mouse clicks | Programmatic 3D baffle course (`get_obstacles.m`, 32 blocked voxels) |
| **Neighbor Expansion** | Up to 8 planar neighbors | Up to 26 volumetric neighbors (3 × 3 × 3 cube) |
| **OPEN List Structure** | M × 8 matrix | M × 10 matrix (tracks Z, Parent Z, and shifted cost indices) |
| **Distance Heuristics** | 2D Euclidean only | Configurable: 3D Euclidean, 3D Manhattan, and 3D Frenet-Serret (T, N, B) |
| **Visualization** | Flat 2D `plot()` | Translucent 3D voxel rendering (`plot_voxel.m` with `patch` & `plot3`) |
| **Start-Node Bug Fix** | Path stops 1 cell short of start | Appends `[xStart, yStart, zStart]` to connect start and target centers |

---

## Repository Architecture

* **Main Search Script:** Initializes the 6 × 6 × 6 grid, executes the A* loop from `(1, 1, 1)` to `(6, 6, 6)`, measures execution timing (`tic`/`toc`), and plots the optimal path.
* **`get_obstacles.m`:** Uses `meshgrid` to generate a repeatable 3D two-wall baffle course (two offset 4 × 4 walls totaling 32 blocked voxels, ~14.8% of the volume).
* **`expand_array_mod.m`:** Evaluates up to 26 surrounding 3D voxel neighbors (orthogonal step cost 1.0, planar diagonal √2 ≈ 1.414, 3D space diagonal √3 ≈ 1.732).
* **`distance_mod.m`:** Computes heuristic cost `h(n)` across four benchmarked configurations, including a **cached 3D Frenet-Serret frame** (`persistent` memory) projected along a smooth 3D reference curve.
* **`insert_open_mod.m` / `min_fn_mod.m` / `node_index_mod.m`:** Synchronized helper functions updated to handle 10-column `OPEN` and 3-column `CLOSED` indexing.
* **`plot_voxel.m`:** Renders semi-transparent 1 × 1 × 1 cubes (`FaceAlpha = 0.45`) for start (blue), target (green), and obstacles (red) so interior 3D trajectories remain clearly visible.

---

## Benchmark Results (32-Voxel Baffle Course)

Evaluated across two consecutive runs to separate MATLAB cold-start JIT compilation from steady-state execution:

| Metric | 3D Euclidean | 3D Manhattan | 3D Frenet V1 (Cached) | 3D Frenet V2 (No Cache) |
| :--- | :---: | :---: | :---: | :---: |
| **Cold-Start Time (Run 1)** | 0.0467 s | 0.0491 s | 0.0402 s | 0.1319 s |
| **Steady-State Time (Run 2)** | 0.0144 s | **0.0135 s** | 0.0149 s | 0.1052 s |
| **Nodes Visited (`CLOSED`)** | 129 voxels | 140 voxels | **105 voxels (-18.6%)** | 109 voxels |
| **Nodes Generated (`OPEN`)** | 167 voxels | **158 voxels** | 166 voxels | 171 voxels |
| **Total Path Steps** | **10 steps** | 11 steps | **10 steps** | **10 steps** |
| **Euclidean Path Length** | **11.88 units** | 12.66 units | **11.88 units** | **11.88 units** |
| **Direction Changes (Bends)** | **5 bends** | 6 bends | **5 bends** | **5 bends** |

### Key Takeaways
* **Search Efficiency:** Guiding search along a curved 3D Frenet-Serret reference frame reduced explored nodes (`CLOSED` list) by **18.6%** compared to 3D Euclidean (105 vs. 129 voxels) while achieving the exact same optimal 11.88-unit path length.
* **Persistent Memory Speedup:** Caching the 3D reference curve and `(T, N, B)` unit vectors with MATLAB's `persistent` keyword cut steady-state Frenet runtime by **85.8%** (0.1052 s → 0.0149 s, over 7× faster), matching basic Euclidean speed.

---

## Limitations & Future Work

* **Ground Vehicle Grade Constraints:** The current 26-neighbor model permits steep vertical transitions suited for aerial drones; adapting this for passenger vehicles requires slope/grade limits in `expand_array_mod.m` and vertical movement penalties in `distance_mod.m`.
* **Scalability:** Replacing linear `OPEN` list scans in `min_fn_mod.m` with a binary heap / priority queue to support larger, high-resolution city and bridge maps.

---

## References & Acknowledgments

* **Base 2D Framework:** Adapted from Paul Premakumar (2016), [A* (A Star) Search for Path Planning Tutorial (Version 1.2.0)](https://www.mathworks.com/matlabcentral/fileexchange/26248-a-a-star-search-for-path-planning-tutorial?s_tid=srchtitle_support_results_12_Path+Planning), MATLAB Central File Exchange.
* **Academic Context:** Developed for **ECEN 331 (Autonomous Vehicle Systems)** at Santa Clara University under the guidance of Prof. Tokunbo Ogunfunmi.
