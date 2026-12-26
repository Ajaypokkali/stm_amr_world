# Guide Robot Navigation Benchmarks

## World: `world_dynamic.sdf` (Start: `0.5, 0.0` → Goal: `9.0, 6.0`)

| Stack | Trials | Success Rate | Avg Time (s) | Collisions | Key Failure Modes / Notes |
| :--- | :---: | :---: | :---: | :---: | :--- |
| 1. LiDAR-Only (`/scan`) | 3 | 3/3 (100%) | ~45 | 2 | Cleared static obstacles and 90° bend; occasional bumps with non-yielding crossing actor |
| 2. Camera-Only (`/cam_scan`) | 3 | 0/3 (0%) | - | 0 | Drives cleanly on open segments, but creeps close to obstacles and freezes/stalls (narrow FoV + close-range blind zone); reverses blind when goal is behind camera |
| 3. Camera + 6x ToF + 3x US | - | - | - | - | - |
| 4. Other (e.g., Teacher-Student) | - | - | - | - | - |
