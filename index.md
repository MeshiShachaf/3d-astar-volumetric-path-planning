<div style="margin-bottom: 24px; padding-bottom: 12px; border-bottom: 1px solid #eaecef;">
  <a href="https://github.io" style="margin-right: 16px; font-weight: bold;">← Back to Portfolio</a>
  <a href="https://github.com/MeshiShachaf/3d-astar-volumetric-path-planning" style="margin-right: 16px;">GitHub Repo</a>
  <a href="#results">Benchmarks</a>
</div>

# 3D Volumetric Path Planner

An upgraded spatial search engine in MATLAB built to model multi-level routing through ramps, overpasses, and parking decks.

## Key Highlights
* **Full 3D Expansion:** Evaluates 26 neighboring cubes in a 6×6×6 grid instead of flat 2D movement.
* **Heuristic Comparison:** Tests straight-line, grid-step, and curve-following distance metrics side by side.
* **Transparent Rendering:** Draws translucent cubes so internal paths remain easy to inspect.

## Visual Overview
<img src="../media/your-image-filename.png" alt="3D trajectory plot" style="border-radius: 8px; max-width: 100%; border: 1px solid #ddd;" />

## Results {#results}
* **Fewer Explored Nodes:** Curve-guided search cut visited cubes by **18.6%** (105 vs. 129) while keeping the optimal 11.88-unit path.
* **Faster Steady Execution:** Caching the reference frame reduced solve time by **85.8%** (down to 0.0149 s).

### What Is Happening in the Results

* **Search Efficiency vs. Path Optimality:** Guiding the search along a 3D Frenet-Serret curve cuts visited voxels from 129 down to 105 (an **18.6% reduction**) while matching the exact shortest path length (**11.88 units** in 10 steps with 5 bends). Manhattan distance runs slightly faster in steady state (**0.0135 s**) because it avoids square roots, but it overestimates diagonal steps, causing it to visit more voxels (**140**) and take a longer, non-optimal path (**12.66 units**).
* **Persistent Memory Speedup:** Recomputing the 3D reference curve and `(T, N, B)` frame at every voxel takes **0.1052 s** in steady state (Uncached V2). Storing the curve in MATLAB's `persistent` memory (Cached V1) drops steady-state runtime to **0.0149 s**—an **85.8% reduction** (over **7× faster**), matching basic Euclidean speed (**0.0144 s**).
* **Cold-Start Execution Order (Run 1):** Run 1 reflects MATLAB's initial JIT compilation overhead. Because the tests were run sequentially in one session, whichever heuristic ran first absorbed the startup penalty for compiling shared helper functions, making later cold runs appear slightly faster than simpler math. **Run 2 (Steady-State)** reflects true algorithmic runtime.
* **Tie-Breaking Variance (105 vs. 109 Visited Voxels):** Both Frenet versions use the same underlying curve geometry, so the small difference in visited nodes (`105` vs. `109`) occurs when neighboring voxels have identical `f(n)` costs. Tiny floating-point differences (`~1e-16`) or insertion order determine which tied voxel is popped first, slightly shifting the search frontier without changing the final 11.88-unit path.

