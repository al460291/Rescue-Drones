# Experimental Evaluation

## Objective and protocol

Evaluate whether the simulated drone can traverse a search region, detect faces, estimate positions, avoid duplicate confirmed candidates and subsequently initiate the return. The initial configuration searched a region derived from approximate GPS coordinates. Inspection of the actual Gazebo world revealed a coordinate mismatch; the final configuration uses a calibrated approximate search centre and not individual survivor poses.

## Recorded runs

| Variable | Initial | Final |
|---|---:|---:|
| Search centre (world metres) | (-30, -41) | (34, -35.5) |
| Scan centreline bounds | 18 × 18 m | 18 × 18 m |
| Height (m) | 3.0 | 3.0 |
| Lane spacing (m) | 3.0 | 2.0 |
| Rotations | 1 | 8 |
| Waypoints reached | 15 | 21 |
| Matched survivors | 0 | 6 |
| Search duration (wall seconds) | 553.93 | 736.29 |
| Recording endpoint | Search completion | Start of return |

The 182.36 s (32.9%) increase is an observed difference, not an isolated causal effect of the detector. CPU-only rendering, different travel distances, extra scan lines, and multiple rotation passes all affect the measurement. No repeated trials or controlled single-variable ablations are available.

## Ground-truth validation

The reference data were read from Gazebo using the `gz model -m MODEL --pose` command for `face1` through `face6`. The reference CSV stores model origins, not annotated centre-of-face positions. These positions are used only by the offline evaluation script and are not provided to the live detector.

The offline script chooses the one-to-one assignment that minimises the sum of Euclidean distances between estimated face positions and reference origins. For six estimates and six references, the exhaustive permutation search is tractable (6! = 720 candidates). All six estimated positions are within 1.19 m of different model origins.

The observed nearest correspondence is unambiguous in this scene: each estimate is close to a different survivor and all six references are represented.

| Statistic | Value |
|---|---:|
| Matched unique survivors | 6/6 |
| Scene-level detection coverage | 100% |
| Mean centre-to-model-origin distance | 1.1385 m |
| RMS centre-to-model-origin distance | 1.1404 m |
| Maximum centre-to-model-origin distance | 1.1875 m |
| Median centre-to-model-origin distance | 1.1738 m |

These distances include the physical displacement between the simulated head and the model origin. They should not be called pure localisation errors. A face-centre reference, synchronised pose/image timestamps and repeated trials would be needed for rigorous geometric accuracy claims.

See [localization_validation.csv](../results/localization_validation.csv) for the assignments and [ground_truth_model_origins.csv](../results/ground_truth_model_origins.csv) for the reference data. The raw simulator JSON intentionally preserves `ground_truth_verified: false`; its candidates are validated separately here.

## Detection observations

The final run contains 276 processed images with detections and six confirmed tracks. Their observation counts are 41, 17, 68, 30, 28 and 32. A single survivor can be detected in many images. Accordingly, neither the image count nor the observation sum should be treated as the number of people.

The maximal simultaneous count is one face. The spatial association procedure accumulates a total of six distinct confirmed candidates. In this recorded run all six match one distinct reference; however, false positives at the frame level were not manually labelled, so per-frame precision and recall cannot be reported.

## Mission status

The supplied raw JSON has status `returning`, rather than `landed`. It confirms all waypoints reached and the initiation of the return. The field `mission_elapsed_wall_s` is equal to the search time at this checkpoint and must not be interpreted as total mission duration including the landing. The recorded horizontal path is likewise measured up to this checkpoint.

## Further experiments

- Repeat the final configuration three or more times and report mean and standard deviation.
- Keep the region fixed and compare lane spacing, e.g. 2 m versus 3 m.
- Compare single-rotation and multi-rotation detections while holding all other parameters fixed.
- Compare false-positive rejection thresholds using manually labelled frames.
- Validate estimated face centres against actual face-centre reference positions.
- Capture the final confirmed count, landing and final `landed` JSON output.

No additional experiments or screenshots have been invented.
