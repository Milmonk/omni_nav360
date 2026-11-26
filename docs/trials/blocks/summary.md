# 360-degree visual navigation - batch evaluation

*2026-11-26T11:18:27, scene "blocks", 20 runs, every run on a new random layout with a random start heading*

| run | seed | success | collisions | min_clearance_m | time_s | distance_m | reference_path_m | path_efficiency | final_error_m | total_rotation_deg | start_yaw_deg | plans | vision_range_mae_m | vision_detection_rate | reason |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 1 | yes | 0 | 0.146 | 42.92 | 20.305 | 18.114 | 0.892 | 0.046 | 0.0 | -138.6 | 20 | 0.025 | 1.0 | goal reached |
| 2 | 2 | yes | 0 | 0.372 | 50.53 | 24.361 | 18.387 | 0.755 | 0.049 | 0.0 | 124.9 | 13 | 0.018 | 1.0 | goal reached |
| 3 | 3 | yes | 0 | 0.33 | 47.11 | 22.461 | 18.168 | 0.809 | 0.034 | 0.0 | 36.3 | 9 | 0.022 | 1.0 | goal reached |
| 4 | 4 | yes | 0 | 0.215 | 42.73 | 20.397 | 18.393 | 0.902 | 0.032 | 0.0 | 132.4 | 14 | 0.023 | 1.0 | goal reached |
| 5 | 5 | yes | 0 | 0.188 | 42.13 | 19.855 | 18.048 | 0.909 | 0.039 | 0.0 | 137.4 | 9 | 0.024 | 1.0 | goal reached |
| 6 | 6 | yes | 0 | 0.234 | 44.56 | 21.2 | 18.527 | 0.874 | 0.04 | 0.0 | -149.6 | 14 | 0.026 | 1.0 | goal reached |
| 7 | 7 | yes | 0 | 0.22 | 45.34 | 21.584 | 18.321 | 0.849 | 0.043 | 0.0 | -8.5 | 10 | 0.023 | 1.0 | goal reached |
| 8 | 8 | yes | 0 | 0.147 | 47.5 | 22.46 | 18.211 | 0.811 | 0.031 | 0.0 | 25.1 | 14 | 0.025 | 1.0 | goal reached |
| 9 | 9 | yes | 0 | 0.182 | 42.52 | 20.041 | 18.17 | 0.907 | 0.048 | 0.0 | 59.1 | 11 | 0.021 | 0.9999 | goal reached |
| 10 | 10 | yes | 0 | 0.085 | 55.52 | 25.549 | 17.864 | 0.699 | 0.033 | 0.0 | 61.8 | 20 | 0.021 | 1.0 | goal reached |
| 11 | 11 | yes | 0 | 0.196 | 41.71 | 19.983 | 18.128 | 0.907 | 0.043 | 0.0 | 20.4 | 10 | 0.025 | 1.0 | goal reached |
| 12 | 12 | yes | 0 | 0.312 | 43.13 | 20.718 | 18.312 | 0.884 | 0.034 | 0.0 | -3.2 | 12 | 0.026 | 0.9998 | goal reached |
| 13 | 13 | yes | 0 | 0.167 | 46.72 | 22.129 | 18.508 | 0.836 | 0.035 | 0.0 | 161.3 | 16 | 0.025 | 1.0 | goal reached |
| 14 | 14 | yes | 0 | 0.274 | 46.92 | 22.464 | 18.232 | 0.812 | 0.036 | 0.0 | -29.0 | 15 | 0.024 | 0.9999 | goal reached |
| 15 | 15 | yes | 0 | 0.204 | 44.92 | 21.471 | 17.864 | 0.832 | 0.045 | 0.0 | -110.4 | 13 | 0.027 | 0.9999 | goal reached |
| 16 | 16 | yes | 0 | 0.225 | 44.71 | 21.502 | 18.218 | 0.847 | 0.032 | 0.0 | -32.7 | 7 | 0.022 | 0.9999 | goal reached |
| 17 | 17 | yes | 0 | 0.283 | 40.94 | 19.539 | 17.985 | 0.92 | 0.032 | 0.0 | -38.9 | 11 | 0.024 | 0.9999 | goal reached |
| 18 | 18 | yes | 0 | 0.293 | 42.11 | 20.215 | 18.082 | 0.894 | 0.038 | 0.0 | -76.6 | 5 | 0.026 | 1.0 | goal reached |
| 19 | 19 | yes | 0 | 0.192 | 47.73 | 22.754 | 17.867 | 0.785 | 0.039 | 0.0 | -31.9 | 19 | 0.024 | 1.0 | goal reached |
| 20 | 20 | yes | 0 | 0.137 | 45.53 | 21.412 | 17.921 | 0.837 | 0.032 | 0.0 | -157.4 | 12 | 0.023 | 1.0 | goal reached |

* **success rate: 20/20 (100 %)**, collisions in total: 0
* minimum real clearance over all runs: 0.085 m (mean of per-run minima 0.22 m)
* mean time 45.264 s, mean path efficiency 0.848, mean speed 0.476 m/s, mean stopping error 0.038 m
* largest total heading change of a run: 0.0 deg
* vision: mean range error 0.024 m, detection rate 1.0, phantom rate 0.001
