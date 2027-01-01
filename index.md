3D Volumetric Path Planner

An upgraded spatial routing engine in MATLAB designed for multi-level vehicle navigation across ramps, overpasses, and stacked parking decks.

Visual Overview

(Replace your-image-filename.png above with an image file inside your media folder.)

System Upgrades {#system-upgrades}

• 26-Neighbor Volumetric Search: Expands through a 6×6×6 grid (216 voxels) with orthogonal (1.0), planar diagonal (√2), and space diagonal (√3) step costs.
• Repeatable Baffle Course: Uses programmatic walls (32 blocked cells, ~14.8% density) to test obstacle avoidance consistently.
• Custom Heuristic Suite: Compares straight-line, grid-step, and curve-following distance metrics side by side.
• Translucent Rendering: Plots semi-transparent cubes so interior 3D trajectories remain visible from any angle.

Benchmark Results {#benchmarks}

Tested on the 32-voxel obstacle course across two runs to separate MATLAB startup compilation from steady-state speed:
• 3D Euclidean: 129 visited voxels | 10 steps (11.88 units, 5 bends) | 0.0467 s cold / 0.0144 s steady
• 3D Manhattan: 140 visited voxels | 11 steps (12.66 units, 6 bends) | 0.0491 s cold / 0.0135 s steady
• 3D Frenet (Cached): 105 visited voxels (-18.6%) | 10 steps (11.88 units, 5 bends) | 0.0402 s cold / 0.0149 s steady
• 3D Frenet (Uncached): 109 visited voxels | 10 steps (11.88 units, 5 bends) | 0.1319 s cold / 0.1052 s steady

What Is Happening in the Results

• Search Efficiency vs. Path Optimality: Guiding search along a curved reference frame cuts visited voxels from 129 to 105 (18.6% fewer) while preserving the shortest path (11.88 units, 10 steps, 5 bends). Grid-step Manhattan distance runs slightly faster (0.0135 s) by skipping square roots, but overestimates diagonals—visiting 140 voxels and producing a longer 12.66-unit route.
• Persistent Memory Speedup: Recomputing the reference frame at every voxel takes 0.1052 s (Uncached). Storing the curve in MATLAB's persistent memory (Cached) drops steady runtime to 0.0149 s—an 85.8% speedup (over 7× faster), matching basic Euclidean speed (0.0144 s).
• Cold-Start Run Order (Run 1): Initial run times include MATLAB's one-time JIT compilation overhead. Because scripts ran sequentially in one session, whichever method executed first absorbed the shared helper startup cost, making later cold runs appear faster than simpler math. Run 2 shows true steady-state speed.
• Tie-Breaking Variance (105 vs. 109 Visited): Both curve-guided versions share the same geometry. The small difference in explored cubes happens when adjacent voxels share identical f(n) scores—tiny floating-point differences (~1e-16) or insertion order determine which tied cube expands first without changing the final 11.88-unit path.
