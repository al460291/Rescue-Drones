# Drone Rescue People — Autonomous Search and Rescue

This project implements an autonomous search-and-rescue drone in the Robotics Academy / Unibotics simulator. The drone takes off, flies to an approximate search region, scans the area in a systematic zigzag pattern, detects faces using OpenCV, estimates their world coordinates, groups repeated observations and initiates an automatic return to the boat.

**Latest recorded result:** all 21 navigation waypoints completed and six confirmed detections matched one-to-one to the six simulated survivors. The search finished in **736.29 s** (wall-clock time). The supplied log records the return phase, so the final landing has not yet been verified.

## Results at a glance

| Metric | Initial search | Final search |
|---|---:|---:|
| Matched survivors | 0/6 | 6/6 |
| Detection coverage | 0% | 100% |
| Waypoints reached | 15/15 | 21/21 |
| Flight altitude | 3.0 m | 3.0 m |
| Scan line spacing | 3.0 m | 2.0 m |
| Image orientations tested | 1 | 8 |
| Time until search completion | 553.93 s | 736.29 s |

![Comparison of search time and matched survivors](figures/performance.png)

The initial run searched in the wrong coordinate region. Correcting this, incorporating rotation-tolerant detection and refining the scan produced a successful search. Because several settings were changed together, the table is a **development comparison**, not an isolated comparison of the effects of individual parameters.

## 1. Technologies and requirements

- Robotics Academy / [Unibotics](https://unibotics.org/), using the Local ROS2 Robotics Backend.
- Docker Desktop on Windows (WSL2 recommended).
- Python, OpenCV, NumPy, HAL and WebGUI inside the Robotics Backend.
- Gazebo and ROS 2 provided by the backend container.

The experiment ran on CPU-only simulation because GPU acceleration was not detected. The recorded duration is wall-clock time, not Gazebo simulation time.

## 2. Running the exercise

1. Install and start [Docker Desktop](https://www.docker.com/products/docker-desktop/).
2. Open PowerShell and run:

   ```powershell
   docker pull jderobot/robotics-backend:latest
   docker run --rm -it --name rescue_backend -p 6080-6090:6080-6090 -p 1108:1108 -p 7163:7163 jderobot/robotics-backend:latest
   ```

3. Keep the container running. Open [Drone Rescue People](https://unibotics.org/apps/academy/studio/rescue_people).
4. Select **Local ROS2 (Robotics Backend 4)** in the user menu and connect the simulator.
5. Open **code.py**, replace its contents with [the mission implementation](src/rescue_people_final.py), save, reset the simulation and press Play.
6. Enable the camera and terminal panels to monitor detections, the waypoint counter and the mission state.

If a port is already allocated, inspect active containers with `docker ps` and stop an obsolete Robotics Backend instance before launching another. Do not stop unrelated containers. The additional published ports allow the simulator's tool panels to connect. The `latest` image tag may change over time; the exact image digest was not recorded.

## 3. Algorithm

### 3.1 Navigation and area coverage

After taking off to 3 m, the drone approaches the corrected search centre `(34.0, -35.5)`. The 18 × 18 m region is scanned using parallel, alternating passes, spaced 2 m apart. Ten scan lines produce 20 endpoints plus the initial approach waypoint, for 21 waypoints in total.

The centre was calibrated after the initial coordinate mismatch was diagnosed using Gazebo model information. The individual survivor positions are not embedded in or queried by the mission implementation.

### 3.2 Rotation-tolerant face detection

A pretrained frontal-face Haar Cascade detects face candidates in the ventral camera. Since the simulated survivors can have arbitrary orientations, the frame is processed at eight rotation angles. Candidate bounding boxes are transformed back into the original image, and overlapping detections from different rotations are grouped.

To reduce false positives on the water, the detector uses `minNeighbors=5`, `scaleFactor=1.1`, a minimum candidate size of 24 × 24 pixels and two texture checks: grayscale standard deviation and Canny edge density. These are scenario-specific heuristics, not guarantees of recognition in real rescue missions.

### 3.3 Estimating survivor positions

The actual camera information was retrieved from `/drone/ventral_cam/camera_info`:

| Intrinsic parameter | Value |
|---|---:|
| Resolution | 320 × 240 pixels |
| fx | 282.800407 px |
| fy | 282.800446 px |
| cx | 160 px |
| cy | 120 px |
| Distortion coefficients | 0 |

The model configuration indicates a downward-facing camera with a pitch of approximately 1.57 rad. The implementation uses the drone's position and orientation, the camera intrinsics and extrinsics, and the centre of each detected bounding box to construct a world-space viewing ray.

The ray is intersected with a planar sea surface (z = 0) to estimate the face's world position. The theoretical ground footprint at 3 m is approximately 3.39 × 2.55 m, motivating the reduction in scan-line spacing.

### 3.4 Confirmation and duplicate prevention

Estimated face positions within a 1.5 m radius are associated with the same candidate track. The candidate must accumulate at least three observations from changed camera images before being assigned a survivor identifier. A running mean refines its estimated position.

This spatial clustering does not identify a person by facial identity. It assumes that survivors are stationary and sufficiently separated.

### 3.5 Mission controller

```mermaid
flowchart TD
    A[Takeoff] --> B[Approach search centre]
    B --> C[Follow zigzag waypoints]
    C --> D[Detect rotated faces]
    D --> E[Project to world coordinates]
    E --> F[Associate and confirm candidates]
    F --> G{All waypoints reached?}
    G -->|No| C
    G -->|Yes| H[Return to boat]
    H --> I[Land]
    I --> J[Save final mission results]
```

The implementation contains the full return-to-boat and landing logic. The recorded evidence supplied for this version stops at the return state; verified landing evidence remains to be added.

## 4. Experimental evidence

### Initial tests and corrections

| Screenshot | Observation |
|---|---|
| ![Takeoff and camera feed](screenshots/01_takeoff_and_cameras.webp) | Successful takeoff and functional camera feeds at the beginning of development. |
| ![Initial failed search](screenshots/02_initial_search_no_detections.webp) | All 15 initial waypoints completed, with zero detections in the incorrectly located search region. |
| ![Rotated face visible](screenshots/03_rotated_face_not_detected.webp) | A survivor is visible in the lower camera, but its sideways face is not detected by the original frontal-only classifier. |
| ![Water false positives](screenshots/04_water_false_positives.webp) | An overly permissive intermediate detector marks water as faces, motivating stricter thresholds and texture filters. |

These are authentic screenshots from intermediate experiments, including failures. They are not presented as final-run images.

### Final recorded search

The output CSV includes six confirmed survivor candidates; all match a distinct simulated model origin in offline one-to-one assignment. The maximum number of faces visible in one processed image was 1, but the accumulated count across the search was 6.

![Estimated face positions and actual model origins](figures/localization.png)

| Detection | Matched model | Estimated X (m) | Estimated Y (m) | Distance to model origin (m) |
|---|---|---:|---:|---:|
| 1 | face3 | 31.372 | -39.996 | 1.177 |
| 2 | face5 | 24.096 | -34.257 | 1.170 |
| 3 | face1 | 36.007 | -35.085 | 1.011 |
| 4 | face6 | 37.847 | -30.297 | 1.101 |
| 5 | face2 | 41.545 | -38.906 | 1.185 |
| 6 | face4 | 40.103 | -32.817 | 1.187 |

Mean distance to the assigned model origin: **1.139 m**. This distance includes the geometric difference between the model origin and the centre of the face; it is not a direct measure of camera localisation accuracy.

Other final-search metrics:

- 276 processed images with detections.
- 258.17 m of accumulated horizontal travel at the search-completion checkpoint.
- 736.29 s until the search completed and the return phase started.
- 21 of 21 waypoints reached.
- No unmatched confirmed candidate in the supplied six detections under the offline correspondence. This does not establish a frame-level false-positive rate.

See the [detailed experimental evaluation](docs/experimental_evaluation.md) for the calculation and limitations.

## 5. Exporting and reproducing results

The application prints confirmed face positions in its console and writes results inside the backend container. After the search or the landing, while Docker is still running, export the files:

```powershell
docker cp rescue_backend:/tmp/rescue_survivors.csv .
docker cp rescue_backend:/tmp/rescue_summary.json .
```

The application updates these files if landing is confirmed. The supplied JSON is preserved exactly as captured with status `returning`.

To reproduce the offline validation and the two charts from the recorded CSV, JSON and reference model positions:

```bash
python -m pip install matplotlib
python scripts/evaluate_results.py
```

## 6. Repository structure

```text
.
├── README.md
├── src/
│   └── rescue_people_final.py
├── screenshots/
│   └── development evidence
├── figures/
│   ├── performance.png
│   └── localization.png
├── results/
│   ├── rescue_survivors.csv
│   ├── rescue_summary.json
│   ├── experiments.csv
│   ├── ground_truth_model_origins.csv
│   └── localization_validation.csv
├── docs/
│   └── experimental_evaluation.md
└── scripts/
    └── evaluate_results.py
```

## 7. Conclusions and limitations

The final search covers the correct region and consistently registers six distinct candidates in the supplied run. The development process demonstrated the importance of coordinate conversion, rotational invariance, false-positive rejection, camera calibration and spatial association.

The final search took 182.36 s longer than the initial run, a 32.9% increase, but found all six simulated survivors rather than none. This is not a controlled benchmark because region, spacing and detector configuration changed together. Future testing should repeat each configuration several times and vary one parameter at a time. In particular, localisation needs face-centre ground truth rather than model origins to determine the true geometric error.

Return and landing are implemented; the supplied result only verifies the start of the return. Final-run screenshots of the confirmed survivor count and the completed landing should be added when available.

## References

- [Robotics Academy — Rescue People exercise and HAL API](https://jderobot.github.io/RoboticsAcademy/exercises/Drones/rescue_people)
- [OpenCV — Face Detection using Haar Cascades](https://docs.opencv.org/4.5.5/d2/d99/tutorial_js_face_detection.html)
- [Unibotics — User Guide](https://unibotics.org/user_guide)
- [Gazebo Sim — Model command](https://gazebosim.org/api/sim/8/model_command.html)
