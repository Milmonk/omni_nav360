# 360-degree visual navigation - batch evaluation

*2026-10-01T15:00:45, scene "blocks", 20 runs, every run on a new random layout with a random start heading*

| run | seed | success | collisions | min_clearance_m | time_s | distance_m | reference_path_m | path_efficiency | final_error_m | total_rotation_deg | start_yaw_deg | plans | vision_range_mae_m | vision_detection_rate | reason |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 1 | yes | 0 | 0.3 | 32.75 | 15.606 | 13.616 | 0.872 | 0.038 | 0.0 | -92.3 | 7 | 0.032 | 1.0 | goal reached |
| 2 | 2 | yes | 0 | 0.23 | 31.74 | 14.915 | 13.414 | 0.899 | 0.031 | 0.0 | 164.8 | 6 | 0.027 | 1.0 | goal reached |
| 3 | 3 | yes | 0 | 0.343 | 30.94 | 14.654 | 13.511 | 0.922 | 0.034 | 0.0 | 139.2 | 6 | 0.028 | 1.0 | goal reached |
| 4 | 4 | yes | 0 | 0.365 | 30.75 | 14.631 | 13.475 | 0.921 | 0.044 | 0.0 | 133.5 | 6 | 0.027 | 1.0 | goal reached |
| 5 | 5 | yes | 0 | 0.291 | 33.54 | 15.98 | 13.424 | 0.84 | 0.041 | 0.0 | 156.2 | 9 | 0.032 | 1.0 | goal reached |
| 6 | 6 | yes | 0 | 0.355 | 31.35 | 14.905 | 13.798 | 0.926 | 0.043 | 0.0 | -152.8 | 4 | 0.028 | 1.0 | goal reached |
| 7 | 7 | yes | 0 | 0.348 | 38.33 | 18.114 | 13.447 | 0.742 | 0.041 | 0.0 | -77.6 | 12 | 0.022 | 1.0 | goal reached |
| 8 | 8 | yes | 0 | 0.157 | 33.34 | 15.589 | 13.423 | 0.861 | 0.043 | 0.0 | -157.4 | 7 | 0.024 | 1.0 | goal reached |
| 9 | 9 | yes | 0 | 0.161 | 32.73 | 15.211 | 13.861 | 0.911 | 0.035 | 0.0 | 120.4 | 10 | 0.024 | 1.0 | goal reached |
| 10 | 10 | yes | 0 | 0.226 | 32.75 | 15.409 | 13.576 | 0.881 | 0.035 | 0.0 | -88.5 | 8 | 0.027 | 1.0 | goal reached |
| 11 | 11 | yes | 0 | 0.337 | 34.14 | 16.233 | 13.626 | 0.839 | 0.035 | 0.0 | -54.7 | 7 | 0.024 | 1.0 | goal reached |
| 12 | 12 | yes | 0 | 0.321 | 31.35 | 14.875 | 13.557 | 0.911 | 0.043 | 0.0 | 88.5 | 7 | 0.027 | 1.0 | goal reached |
| 13 | 13 | yes | 0 | 0.284 | 30.96 | 14.637 | 13.691 | 0.935 | 0.037 | 0.0 | 73.0 | 5 | 0.031 | 1.0 | goal reached |
| 14 | 14 | yes | 0 | 0.28 | 33.15 | 15.782 | 13.389 | 0.848 | 0.047 | 0.0 | 138.5 | 7 | 0.032 | 1.0 | goal reached |
| 15 | 15 | yes | 0 | 0.347 | 35.73 | 16.808 | 13.893 | 0.827 | 0.036 | 0.0 | 84.2 | 9 | 0.03 | 1.0 | goal reached |
| 16 | 16 | yes | 0 | 0.431 | 33.0 | 15.676 | 13.522 | 0.863 | 0.032 | 0.0 | 101.6 | 4 | 0.026 | 1.0 | goal reached |
| 17 | 17 | yes | 0 | 0.329 | 31.94 | 15.158 | 13.612 | 0.898 | 0.034 | 0.0 | 8.2 | 7 | 0.025 | 0.9998 | goal reached |
| 18 | 18 | yes | 0 | 0.165 | 35.94 | 16.697 | 13.535 | 0.811 | 0.033 | 0.0 | 131.6 | 9 | 0.022 | 0.9999 | goal reached |
| 19 | 19 | yes | 0 | 0.402 | 33.94 | 16.242 | 13.455 | 0.828 | 0.033 | 0.0 | -36.4 | 8 | 0.023 | 1.0 | goal reached |
| 20 | 20 | yes | 0 | 0.333 | 31.54 | 14.95 | 13.904 | 0.93 | 0.035 | 0.0 | -138.9 | 8 | 0.027 | 0.9999 | goal reached |

* **success rate: 20/20 (100 %)**, collisions in total: 0
* minimum real clearance over all runs: 0.157 m (mean of per-run minima 0.3 m)
* mean time 32.995 s, mean path efficiency 0.873, mean speed 0.473 m/s, mean stopping error 0.037 m
* largest total heading change of a run: 0.0 deg
* vision: mean range error 0.027 m, detection rate 1.0, phantom rate 0.001
