# 360-degree visual navigation - batch evaluation

*2026-10-01T14:48:41, scene "room", 20 runs, every run on a new random layout with a random start heading*

| run | seed | success | collisions | min_clearance_m | time_s | distance_m | reference_path_m | path_efficiency | final_error_m | total_rotation_deg | start_yaw_deg | plans | vision_range_mae_m | vision_detection_rate | reason |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 1 | yes | 0 | 0.206 | 33.36 | 15.868 | 13.527 | 0.852 | 0.035 | 0.0 | -42.7 | 6 | 0.018 | 0.9998 | goal reached |
| 2 | 2 | yes | 0 | 0.447 | 30.34 | 14.421 | 14.11 | 0.978 | 0.036 | 0.0 | 150.3 | 2 | 0.02 | 0.9999 | goal reached |
| 3 | 3 | yes | 0 | 0.385 | 30.36 | 14.434 | 13.705 | 0.949 | 0.039 | 0.0 | 118.5 | 5 | 0.018 | 0.9999 | goal reached |
| 4 | 4 | yes | 0 | 0.393 | 29.13 | 13.841 | 13.577 | 0.981 | 0.042 | 0.0 | 164.1 | 1 | 0.021 | 0.9999 | goal reached |
| 5 | 5 | yes | 0 | 0.394 | 30.75 | 14.598 | 13.589 | 0.931 | 0.035 | 0.0 | 88.7 | 6 | 0.02 | 1.0 | goal reached |
| 6 | 6 | yes | 0 | 0.508 | 33.16 | 15.592 | 13.628 | 0.874 | 0.04 | 0.0 | 105.7 | 8 | 0.02 | 0.9998 | goal reached |
| 7 | 7 | yes | 0 | 0.428 | 33.53 | 15.979 | 13.561 | 0.849 | 0.036 | 0.0 | 93.4 | 4 | 0.017 | 1.0 | goal reached |
| 8 | 8 | yes | 0 | 0.526 | 33.55 | 16.048 | 13.621 | 0.849 | 0.043 | 0.0 | -49.7 | 5 | 0.016 | 1.0 | goal reached |
| 9 | 9 | yes | 0 | 0.639 | 36.16 | 17.338 | 13.586 | 0.784 | 0.037 | 0.0 | -60.0 | 6 | 0.015 | 1.0 | goal reached |
| 10 | 10 | yes | 0 | 0.701 | 33.56 | 16.029 | 13.48 | 0.841 | 0.045 | 0.0 | -132.4 | 2 | 0.02 | 1.0 | goal reached |
| 11 | 11 | yes | 0 | 0.441 | 29.54 | 14.05 | 13.578 | 0.966 | 0.046 | 0.0 | -179.2 | 3 | 0.018 | 0.9997 | goal reached |
| 12 | 12 | yes | 0 | 0.194 | 33.54 | 15.913 | 13.764 | 0.865 | 0.038 | 0.0 | 77.5 | 9 | 0.017 | 0.9998 | goal reached |
| 13 | 13 | yes | 0 | 0.51 | 31.36 | 14.982 | 13.89 | 0.927 | 0.048 | 0.0 | 162.6 | 2 | 0.019 | 1.0 | goal reached |
| 14 | 14 | yes | 0 | 0.371 | 34.13 | 16.346 | 13.602 | 0.832 | 0.046 | 0.0 | 131.2 | 5 | 0.016 | 0.9997 | goal reached |
| 15 | 15 | yes | 0 | 0.623 | 29.74 | 14.139 | 13.641 | 0.965 | 0.044 | 0.0 | 121.2 | 3 | 0.018 | 1.0 | goal reached |
| 16 | 16 | yes | 0 | 0.477 | 31.74 | 15.164 | 13.848 | 0.913 | 0.046 | 0.0 | 177.6 | 3 | 0.016 | 0.9998 | goal reached |
| 17 | 17 | yes | 0 | 0.184 | 32.54 | 15.399 | 13.581 | 0.882 | 0.038 | 0.0 | 92.8 | 7 | 0.018 | 0.9999 | goal reached |
| 18 | 18 | yes | 0 | 0.34 | 30.94 | 14.672 | 13.474 | 0.918 | 0.036 | 0.0 | 76.5 | 3 | 0.02 | 1.0 | goal reached |
| 19 | 19 | yes | 0 | 0.515 | 35.54 | 16.858 | 13.864 | 0.822 | 0.047 | 0.0 | 23.3 | 8 | 0.017 | 0.9999 | goal reached |
| 20 | 20 | yes | 0 | 0.383 | 37.96 | 18.203 | 13.434 | 0.738 | 0.033 | 0.0 | -11.1 | 9 | 0.014 | 1.0 | goal reached |

* **success rate: 20/20 (100 %)**, collisions in total: 0
* minimum real clearance over all runs: 0.184 m (mean of per-run minima 0.433 m)
* mean time 32.546 s, mean path efficiency 0.886, mean speed 0.476 m/s, mean stopping error 0.04 m
* largest total heading change of a run: 0.0 deg
* vision: mean range error 0.018 m, detection rate 1.0, phantom rate 0.001
