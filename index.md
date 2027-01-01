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
