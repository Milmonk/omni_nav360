# 360-degree visual navigation - batch evaluation

*2026-11-26T11:02:18, scene "room", 20 runs, every run on a new random layout with a random start heading*

| run | seed | success | collisions | min_clearance_m | time_s | distance_m | reference_path_m | path_efficiency | final_error_m | total_rotation_deg | start_yaw_deg | plans | vision_range_mae_m | vision_detection_rate | reason |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 1 | yes | 0 | 0.293 | 44.53 | 21.289 | 18.023 | 0.847 | 0.048 | 0.0 | 158.9 | 12 | 0.02 | 1.0 | goal reached |
| 2 | 2 | yes | 0 | 0.285 | 42.73 | 20.512 | 18.558 | 0.905 | 0.031 | 0.0 | 73.8 | 11 | 0.017 | 1.0 | goal reached |
| 3 | 3 | yes | 0 | 0.262 | 44.54 | 21.468 | 18.219 | 0.849 | 0.047 | 0.0 | 145.3 | 9 | 0.016 | 1.0 | goal reached |
| 4 | 4 | yes | 0 | 0.328 | 40.51 | 19.456 | 17.946 | 0.922 | 0.033 | 0.0 | 73.9 | 5 | 0.018 | 0.9999 | goal reached |
| 5 | 5 | yes | 0 | 0.162 | 45.9 | 21.907 | 18.156 | 0.829 | 0.04 | 0.0 | -6.9 | 16 | 0.019 | 0.9999 | goal reached |
| 6 | 6 | yes | 0 | 0.209 | 50.11 | 24.084 | 18.135 | 0.753 | 0.034 | 0.0 | 90.9 | 15 | 0.017 | 1.0 | goal reached |
| 7 | 7 | yes | 0 | 0.292 | 43.52 | 20.895 | 18.237 | 0.873 | 0.034 | 0.0 | -69.1 | 12 | 0.016 | 0.9995 | goal reached |
| 8 | 8 | yes | 0 | 0.274 | 48.94 | 23.455 | 18.228 | 0.777 | 0.04 | 0.0 | 61.9 | 12 | 0.016 | 0.9999 | goal reached |
| 9 | 9 | yes | 0 | 0.272 | 42.71 | 20.276 | 18.046 | 0.89 | 0.046 | 0.0 | 81.2 | 13 | 0.018 | 1.0 | goal reached |
| 10 | 10 | yes | 0 | 0.214 | 43.54 | 20.731 | 18.122 | 0.874 | 0.047 | 0.0 | 21.1 | 12 | 0.018 | 0.9998 | goal reached |
| 11 | 11 | yes | 0 | 0.209 | 43.73 | 20.768 | 18.351 | 0.884 | 0.041 | 0.0 | -133.3 | 13 | 0.017 | 1.0 | goal reached |
| 12 | 12 | yes | 0 | 0.215 | 45.91 | 21.922 | 18.26 | 0.833 | 0.042 | 0.0 | -138.1 | 14 | 0.015 | 1.0 | goal reached |
| 13 | 13 | yes | 0 | 0.29 | 47.71 | 22.732 | 17.908 | 0.788 | 0.039 | 0.0 | -67.9 | 11 | 0.016 | 1.0 | goal reached |
| 14 | 14 | yes | 0 | 0.358 | 40.51 | 19.523 | 17.985 | 0.921 | 0.037 | 0.0 | 132.7 | 9 | 0.016 | 0.9999 | goal reached |
| 15 | 15 | yes | 0 | 0.225 | 45.72 | 21.862 | 18.237 | 0.834 | 0.035 | 0.0 | 168.4 | 13 | 0.018 | 0.9999 | goal reached |
| 16 | 16 | yes | 0 | 0.342 | 43.52 | 20.909 | 17.943 | 0.858 | 0.033 | 0.0 | 61.3 | 10 | 0.019 | 0.9999 | goal reached |
| 17 | 17 | yes | 0 | 0.194 | 43.74 | 20.825 | 18.076 | 0.868 | 0.04 | 0.0 | -23.5 | 12 | 0.019 | 0.9998 | goal reached |
| 18 | 18 | yes | 0 | 0.242 | 42.93 | 20.552 | 18.068 | 0.879 | 0.047 | 0.0 | -97.1 | 10 | 0.017 | 0.9999 | goal reached |
| 19 | 19 | yes | 0 | 0.237 | 46.1 | 22.3 | 18.151 | 0.814 | 0.037 | 0.0 | 149.9 | 10 | 0.017 | 1.0 | goal reached |
| 20 | 20 | yes | 0 | 0.352 | 47.71 | 22.944 | 18.491 | 0.806 | 0.048 | 0.0 | -160.4 | 14 | 0.018 | 0.9999 | goal reached |

* **success rate: 20/20 (100 %)**, collisions in total: 0
* minimum real clearance over all runs: 0.162 m (mean of per-run minima 0.263 m)
* mean time 44.73 s, mean path efficiency 0.85, mean speed 0.479 m/s, mean stopping error 0.04 m
* largest total heading change of a run: 0.0 deg
* vision: mean range error 0.017 m, detection rate 1.0, phantom rate 0.001
