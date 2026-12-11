# Planar Monocular SLAM

Project for the Probabilistic Robotics course (Prof. Giorgio Grisetti, Sapienza University of Rome).

The project concerns a planar SLAM algorithm for a differential-drive robot equipped with a monocular camera. All code is written in **Octave**.

## Status

**Done so far (10/12/26):**
- Data loading and camera model;
- 3D landmark estimation through pairwise triangulation;
- Aggregation of multiple triangulation estimates for each landmark;
- Evaluation of the initial landmark map using both ground-truth and odometry poses.

**Still to do:**
- Estimate landmark estimate with LS (optional);
- Implement the SLAM optimization (Bundle Adjustment / Least Squares), jointly optimizing planar robot poses and 3D landmark positions.

## Data

Files in `assignment/data/`:

| File | Content |
|------|---------|
| `camera.dat` | Camera matrix `K`, camera-to-robot transform `T_rc`, `z_near`, `z_far`, image size |
| `world.dat` | Ground-truth landmarks `id x y z` (used only for evaluation) |
| `trajectory.dat` | Per frame: odometry pose `[x y theta]` and ground-truth pose `[x y theta]` |
| `meas-XXXXX.dat` | Per frame: `seq`, `gt_pose`, `odom_pose` and observed points (landmark ID and pixel coordinates) |

The dataset contains 200 frames and 1000 landmarks:
- 888 landmarks are observed at least once.
- 838 landmarks are observed at least twice.

Landmark IDs are given, so no Data Association is required.

## Files

| File | Origin | Content |
|------|--------|---------|
| `load_data.m` | | `load_all` loads camera, world, trajectory and measurements; `group_by_landmark` lists the observations of each landmark |
| `camera_model.m` | | `backProject` (pixel to unit ray). Not used by the current pipeline |
| `triangulation.m` | | `pose2T` and `triangulatePair` |
| `landmark_estimation.m` | | `estimateLandmarks` and `estimateLandmarksRobust` |
| `epipolar.m` | course material (small changes) | Triangulation and epipolar geometry functions |
| `assignment/tools/utilities/geometry_helpers_3d.m` | course material | `v2t`, `skew` and other 3D helpers |
| `test_*.m` | | |

## What was reused from the course material

### `epipolar.m`

Provided by the professor.

- **`triangulatePoint`**: finds the closest points on two rays (least squares on the two ray parameters), returns their midpoint and the distance between the rays. Used unchanged.
- **`triangulatePoints`**: applies `triangulatePoint` to a batch of matching pixels, given the camera matrix `K` and the relative transformation `X` between the cameras.

  **Modification:** it now also returns `ok_idx`, the indices of the input points that were triangulated successfully, and reduces `P` and `errors` to just successful points. This allows the resulting estimates to be matched back to their landmark IDs.
- **`projectPoints`**: projects 3D points onto the image. The original implementation used undefined variables (`cam_height`, `cam_width`), so it was modified to receive the image size as arguments.

### `geometry_helpers_3d.m`

Provided by the professor.

- `v2t` builds a 4x4 transformation matrix.
- `skew` is used by `epipolar.m`.

## Added files

### Pairwise triangulation

`triangulatePair(D, i, j, use_gt, min_base)` in `triangulation.m`:

1. Takes the poses of frames `i` and `j` (ground truth or odometry).
2. Builds the camera-to-world transformations:

   `T_wc = T_wr * T_rc`

   using `v2t` (the planar pose `[x y theta]` is embedded as `[x y 0 0 0 theta]`).
3. Computes the relative transformation:

   `X = inv(T_wc_j) * T_wc_i`

   which transforms points from camera `i` to camera `j`.
4. Skips the pair if the camera baseline is smaller than `min_base`.
5. Finds the landmark IDs visible in both frames using `intersect`, keeping the pixel correspondence order consistent with the IDs.
6. Calls the professor's `triangulatePoints`.
7. Keeps points whose depth is between `z_near` and `z_far`.
8. Transforms the resulting points from camera `i` coordinates into the world frame.
9. Returns the landmark IDs, 3D world positions and ray separation errors.

The ray separation is the distance between the closest points on the two viewing rays. It is used as a geometric consistency measure in the course material.

Triangulation does not project anything: the pixels already exist in the measurement files, and the code back-projects them into rays and intersects the rays.

### Initial landmark estimation

`landmark_estimation.m` combines the pairwise estimates into one 3D position per landmark. Both versions group the estimates by landmark ID and take their arithmetic mean.

- **`estimateLandmarks(D, use_gt, min_base)`** (basic): triangulates all pairs of frames (19,900 pairs for 200 frames).
- **`estimateLandmarksRobust(D, use_gt, min_base, min_gap, max_gap, max_ray_gap)`**: same algorithm, with two filters added:
  1. only pairs whose frame gap is between `min_gap` and `max_gap`;
  2. only points whose ray separation is smaller than `max_ray_gap`.

With `min_gap = 1`, `max_gap = 200` and `max_ray_gap = Inf`, the robust version would be identical to the basic one.

The output contains the landmark IDs, the initial landmark positions and the number of estimates contributing to each landmark.

## Pipeline

1. **Image observations:** pixel measurements and landmark IDs from the dataset.
2. **Pairwise matching:** landmarks observed in two different frames.
3. **Triangulation:** `triangulatePair()` calls `triangulatePoints()` to estimate their 3D positions.
4. **Pruning:** unsuitable frame pairs (baseline, and for the robust version frame gap) and unreliable triangulations (depth range, and for the robust version ray separation) are rejected.
5. **Aggregation:** estimates belonging to the same landmark ID are combined.
6. **Initial map:** one 3D position per reconstructed landmark.

With ground-truth poses the map is expressed in the world frame. With odometry poses it is expressed in the odometry frame, which coincides with the world frame at the start of the trajectory (the two differ by about 2 mm at frame 1) and then drifts away from it.

Ground-truth poses are used only to validate the code. The input of the SLAM stage will be the odometry.

## How to run

Run the scripts from the project folder, with the data in `assignment/data/` and the course helpers in `assignment/tools/utilities/`:

```
octave test_loader.m
octave test_triangulation_2.m
octave test_landmark_estimation.m
```

`estimateLandmarks` triangulates every pair of frames, so the full landmark evaluation is slow. The robust version is faster.

Parameters used for the results below: `min_base = 0.05` m, `min_gap = 5`, `max_gap = 30`, `max_ray_gap = 0.05` m.

## Tests

- **`test_loader.m`**: checks that there are 200 measurement files and trajectory rows, and that the poses in the measurement files match `trajectory.dat`;
- **`test_triangulation.m`**: triangulates one frame pair and compares the results against `world.dat`;
- **`test_triangulation_2.m`**:
  1. **IDs:** checks that `world.dat` and the measurements use the same numbering, and that every measured ID exists in `world.dat`;
  2. **Frames:** checks that odometry and ground truth start in approximately the same frame; odometry subsequently drifts;
  3. **Pairs:** triangulates several frame pairs using ground-truth and odometry poses, reporting shared and successfully triangulated landmarks and their median and maximum 3D errors.
- **`test_landmark_estimation.m`**: compares the aggregated landmark map against `world.dat`, using both ground-truth and odometry poses. Reports the median and maximum position error, the number of reconstructed landmarks and the number of estimates with error greater than 0.5 m.

Ground-truth landmarks are used only for evaluation, never for estimating the map.

## Results

### Pairwise triangulation

| Poses | Median error |
|-------|--------------|
| Ground truth | 1e-5 to 6e-4 m |
| Odometry | 0.3 to 1.1 m |

With ground-truth poses, the error is under a millimeter on all tested pairs. This suggests that the triangulation geometry and coordinate-frame conventions are correct.

With odometry, the error is considerably larger due to pose inaccuracies and drift.

Consecutive frames can have insufficient baseline for reliable triangulation. Increasing the temporal separation generally provides better triangulation, although fewer landmarks may be shared between the frames.

### Aggregated landmark estimation

The following results were obtained by evaluating the basic and robust landmark estimators against `world.dat`.

| Poses | Estimator | Landmarks | Median error (m) | Mean error (m) | Maximum error (m) | Error > 0.5 m |
|-------|-----------|-----------|-----------------|--------------------|-------------------|----------------|
| Ground truth | Basic | 838 | 0.000 | 0.000 | 0.003 | 0 |
| Ground truth | Robust | 677 | 0.000 | 0.000 | 0.003 | 0 |
| Odometry | Basic | 793 | 1.031 | 1.365 | 7.594 | 762 |
| Odometry | Robust | 584 | 0.766 | 0.862 | 5.091 | 472 |

Also **computational time** drops with the robust aggregation: from ~35s to ~10. **70% less**.

**Observations:**

- With ground-truth poses, both estimators achieve very high accuracy (maximum error of 3 mm), once again suggesting that the mathematical model is correct;
- With odometry poses, the reconstruction error is substantially larger;
- The robust estimator improves the odometry-based reconstruction: the median error decreases from 1.031 m to 0.766 m (approximately 26%);
- The robust estimator reconstructs fewer landmarks, most likely due to the frame-gap restriction (a landmark seen only in frames closer than `min_gap` or farther than `max_gap` gets no estimate), since the ray-separation filter should reject almost nothing when the poses are exact;
- The two estimators are evaluated on different sets of landmarks (793 vs 584 with odometry), so part of the improvement of the robust version may come from discarding the hardest landmarks.

These results suggest that odometry inaccuracies are the main limitation of the initial map. Robust filtering improves the estimates but cannot compensate for systematic errors in the camera poses.

![Estimated map](figures/estimate_map.png)
Map showing landmarks estimation and the error wrt ground truth. The esteem has been done with the robust function, pruning less valuable estimations. 

## Next steps
1. **Evaluate aggregation methods:** develop Least Squares aggregation;
2. **Visualize the initial map:** plot the estimated landmarks and robot trajectory, comparing them with ground truth for evaluation;
3. **Implement SLAM optimization (Bundle Adjustment / Least Squares)**