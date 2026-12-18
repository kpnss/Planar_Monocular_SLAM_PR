# Planar Monocular SLAM

Project for the Probabilistic Robotics course (Prof. Giorgio Grisetti, Sapienza University of Rome).

The project concerns a planar SLAM algorithm for a differential-drive robot equipped with a monocular camera. All code is written in **Octave**.

## Status

**Done so far (18/12/26):**
- Data loading and camera model;
- Landmark estimation through pairwise triangulation;
- Aggregation of multiple triangulation estimates for each landmark;
- Landmark estimation with least squares on the pixel measurements;
- Evaluation and comparison of the initial landmark maps, using both ground-truth and odometry poses.

**Still to do:**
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
- 888 landmarks are observed at least once;
- 838 landmarks are observed at least twice.

Landmark IDs are given, so no Data Association is required.

## Files

| File | Origin | Content |
|------|--------|---------|
| `load_data.m` | | `load_all` loads camera, world, trajectory and measurements; `group_by_landmark` lists the observations of each landmark |
| `camera_model.m` | | `backProject` (pixel to unit ray). Not used by the current pipeline |
| `triangulation.m` | | `pose2T` and `triangulatePair` |
| `init_landmarks.m` | | Triangulation landmark estimation: `estimateLandmarks` and `estimateLandmarksRobust` |
| `init_landmarks_ls.m` | deeply inspired by course material (modified) | Least squares landmark estimation, pixel measurements: `projectionErrorAndJacobian` and `linearizeProjections`, from the professor's `total_least_squares_projections.m` |
| `report_landmarks.m` | | `reportHeader` and `report`: evaluation of a landmark map against `world.dat`, with the same metrics for both methods |
| `plot_methods_overlap.m` | | Top view overlapping the maps of the two methods and the ground truth |
| `epipolar.m` | course material (small changes) | Triangulation and epipolar geometry functions |
| `assignment/tools/utilities/geometry_helpers_3d.m` | course material | `v2t`, `skew` and other 3D helpers |
| `assignment/tools/utilities/total_least_squares_indices.m` | course material | `poseMatrixIndex` and `landmarkMatrixIndex`, used unchanged |
| `test_*.m` | | Tests and evaluation scripts, see below |

## What was reused from the course material

### `epipolar.m`

Provided by the professor.

- **`triangulatePoint`**: finds the closest points on two rays (least squares on the two ray parameters), returns their midpoint and the distance between the rays. Used unchanged;
- **`triangulatePoints`**: applies `triangulatePoint` to a batch of matching pixels, given the camera matrix `K` and the relative transformation `X` between the cameras.

  **Modification:** it now also returns `ok_idx`, the indices of the input points that were triangulated successfully, and reduces `P` and `errors` to just successful points. This allows the resulting estimates to be matched back to their landmark IDs.
- **`projectPoints`**: projects 3D points onto the image. The original implementation used undefined variables (`cam_height`, `cam_width`), so it was modified to receive the image size as arguments.

### `geometry_helpers_3d.m`

Provided by the professor.

- `v2t` builds a 4x4 transformation matrix;
- `skew` is used by `epipolar.m` and by the Jacobians of the least squares files.

### Least squares: `total_least_squares_*.m`

The least squares landmark estimation is **deeply inspired by the professor's least squares files** (`total_least_squares_projections.m`, `total_least_squares.m`, `total_least_squares_indices.m`), keeping their structure and naming, with the following modifications.

- **`projectionErrorAndJacobian`** (from `total_least_squares_projections.m`): predicts the pixel of a landmark (`K * inv(Xr) * Xl`) and returns the error `z_hat - z` and its Jacobians w.r.t. the camera pose and the landmark;

  **Modifications:** `K` and the image size are set from the dataset (`D.cam`); landmarks with depth `<= 0` are rejected;
- **`linearizeProjections`** (from `total_least_squares_projections.m`): same structure;
- **`total_least_squares_indices.m`**: used unchanged;
- **`doLandmarkLS`** (in `test_landmarks_ls.m`): counterpart of `doTotalLS` of `total_least_squares.m`. The loop is the same (linearize, add damping, solve, update), but it is restricted to the landmark part of the system. The camera poses are constants, so the problem has no gauge freedom: instead of locking the first pose, the pose rows and columns of `H` are dropped. The `boxPlus` of a landmark is a plain sum;
- **Not reused:** `linearizeLandmarks` (measures the 3D position of a landmark, while here only pixels are available) and `linearizePoses` (the poses are not optimized at this stage).

## Added files

### Pairwise triangulation

`triangulatePair(D, i, j, use_gt, min_base)` in `triangulation.m`:

1. Takes the poses of frames `i` and `j` (ground truth or odometry);
2. Builds the camera-to-world transformations:

   `T_wc = T_wr * T_rc`

   using `v2t` (the planar pose `[x y theta]` is embedded as `[x y 0 0 0 theta]`);
3. Computes the relative transformation:

   `X = inv(T_wc_j) * T_wc_i`

   which transforms points from camera `i` to camera `j`;
4. Skips the pair if the camera baseline is smaller than `min_base`;
5. Finds the landmark IDs visible in both frames using `intersect`, keeping the pixel correspondence order consistent with the IDs;
6. Calls the course's `triangulatePoints`;
7. Keeps points whose depth is between `z_near` and `z_far` in both cameras;
8. Transforms the resulting points from camera `i` coordinates into the world frame;
9. Returns the landmark IDs, 3D world positions and ray separation errors.

The ray separation is the distance between the closest points on the two viewing rays. It is used as a geometric consistency measure in the course material.

Triangulation does not project anything: the pixels already exist in the measurement files, and the code back-projects them into rays and intersects the rays.

### Triangulation landmark estimation

`init_landmarks.m` combines the pairwise estimates into one 3D position per landmark. Both versions group the estimates by landmark ID and take their arithmetic mean.

- **`estimateLandmarks(D, use_gt, min_base)`** (basic): triangulates all pairs of frames (19,900 pairs for 200 frames).
- **`estimateLandmarksRobust(D, use_gt, min_base, min_gap, max_gap, max_ray_gap)`**: same algorithm, with two filters added for pruning:
  1. only pairs whose frame gap is between `min_gap` and `max_gap`;
  2. only points whose ray separation is smaller than `max_ray_gap`.

With `min_gap = 1`, `max_gap = 200` and `max_ray_gap = Inf`, the robust version would be identical to the basic one.

The output contains the landmark IDs, the initial landmark positions and the number of estimates contributing to each landmark.

### Least squares landmark estimation

`init_landmarks_ls.m` (error, Jacobian and linearization) and the driver `test_landmarks_ls.m` (data, solver and evaluation) estimate each landmark from **all** its observations at once, instead of averaging pairwise estimates. The camera poses are fixed (used either odometry or ground truth) and the state contains only the landmarks.

1. **Camera poses:** `XR = T_wr * T_rc` for every frame;
2. **Initial guess:** for each landmark with at least two observations, the point closest to all its viewing rays, in closed form (similar to what happens in `triangulatePoint`, extended from two rays to all of them). Landmarks whose rays are almost parallel (`rcond < min_rcond`) are rejected;
3. **Measurements:** the observed pixels `Zp` and the associations `[pose; landmark]`, given by the landmark IDs;
4. **Optimization:** `doLandmarkLS` minimizes the reprojection error (in pixels) with the robust kernel and damping;
5. **Depth check:** a landmark is discarded if its estimate lies outside `[z_near, z_far]` for any camera that observed it. Every triangulated landmark receives depth filtering _ex-post_.

Parameters used for the results below: `damping = 1e-3`, `kernel_threshold = 1e4` (squared pixels), `num_iterations = 15`, `min_rcond = 1e-4`.

### Depth check

Every observed landmark must be inside the range of the cameras that observed it. The **depth** of a landmark with respect to a camera is its distance along the optical axis of the camera (the `z` axis, which is `pw(3)` once the landmark is expressed in the camera frame):

`depth = (X_landmark - camera_center) . z_axis_of_the_camera`

`z_near` and `z_far` (from `camera.dat`) are the limits of the range in which the camera can see. A pixel alone does not give the depth, so the check needs a position estimate: it is a consistency test between the estimate and the cameras that measured it. If the estimate is behind one of those cameras, or outside its range, the estimate and the poses disagree (wrong odometry, or viewing rays with too little parallax).

It is applied where the estimate first becomes available in each method:

- **Triangulation:** in `triangulatePair`, on the estimate of each frame pair, in **both** cameras of the pair. That the point is in front of both cameras is also enforced by `triangulatePoint`. The final average of a landmark is not checked again, because it is built only from estimates that passed the check;
- **Least squares:** after the optimization, on the final estimate of each landmark, in **every** camera that observed it (every measurement of that landmark). A landmark that fails in any of them is discarded. The optimizer itself only rejects measurements that project behind the camera or outside the image;

With ground-truth poses this check should reject almost nothing. With odometry it removes the estimates that are inconsistent with the (drifting) poses: 286 of the 796 landmarks initialized by least squares were discarded this way. So there was a significant reduction. 

## Pipeline

1. **Image observations:** pixel measurements and landmark IDs from the dataset;
2. **Pairwise matching:** landmarks observed in two different frames;
3. **Triangulation:** `triangulatePair()` calls `triangulatePoints()` to estimate their 3D positions;
4. **Pruning:** unsuitable frame pairs (baseline, and for the robust version frame gap) and unreliable triangulations (depth range, and for the robust version ray separation) are rejected;
5. **Aggregation:** estimates belonging to the same landmark ID are combined;
6. **Initial map:** one 3D position per reconstructed landmark.

The least squares branch starts from the same image observations and replaces steps 2 to 5: the initial guess is the point closest to all the viewing rays of a landmark, it is then refined by minimizing the reprojection error over all its observations, and landmarks that are inconsistent with the depth range of their cameras are discarded.

With ground-truth poses the map is expressed in the world frame. With odometry poses it is expressed in the odometry frame, which coincides with the world frame at the start of the trajectory (the two differ by about 2 mm at frame 1) and then drifts away from it.

Ground-truth poses are used only to validate the code. The input of the SLAM stage will be the odometry.

## How to run

Run the scripts from the project folder, with the data in `assignment/data/` and the course helpers in `assignment/tools/utilities/`:

```
octave tests/test_loader.m
octave tests/test_triangulation_2.m
octave tests/test_estimate_landmarks.m
octave tests/test_landmarks_ls.m
octave plot_methods_overlap.m
```

`estimateLandmarks` triangulates every pair of frames, so the full triangulation evaluation is slow. The robust version is faster. The least squares solver builds a dense system (3 unknowns per landmark) and takes about 40 s.

Parameters used for the triangulation results below: `min_base = 0.05` m, `min_gap = 5`, `max_gap = 30`, `max_ray_gap = 0.05` m.

## Tests

- **`test_loader.m`**: checks that there are 200 measurement files and trajectory rows, and that the poses in the measurement files match `trajectory.dat`;
- **`test_triangulation.m`**: triangulates one frame pair and compares the results against `world.dat`;
- **`test_triangulation_2.m`**:
  1. **IDs:** checks that `world.dat` and the measurements use the same numbering, and that every measured ID exists in `world.dat`;
  2. **Frames:** checks that odometry and ground truth start in approximately the same frame; odometry subsequently drifts;
  3. **Pairs:** triangulates several frame pairs using ground-truth and odometry poses, reporting shared and successfully triangulated landmarks and their median and maximum 3D errors.
- **`test_landmarks_triang.m`**: evaluates the triangulation maps (basic and robust) against `world.dat`, using both ground-truth and odometry poses;
- **`test_landmarks_ls.m`**: runs the least squares estimation (odometry poses by default) and evaluates the initial guess and the refined map against `world.dat`; it also plots the maps, the chi evolution and the error histogram;
- **`report_landmarks.m`**: shared by the two previous tests, so that both methods print the same metrics: number of landmarks, median, 90th percentile, RMSE and maximum position error, number of estimates with error greater than 0.5 m, and computation time;
- **`estimate_map_overlap.m`**: overlaps the maps of the two methods, the true landmarks and the trajectories.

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

### Aggregated landmark estimation (triangulation)

The following results were obtained by evaluating the basic and robust triangulation estimators against `world.dat`.

| Poses | Estimator | Landmarks | Median error (m) | 90th percentile (m) | RMSE (m) | Maximum error (m) | Error > 0.5 m | Time (s) |
|-------|-----------|-----------|-----------------|--------------------|----------|-------------------|----------------|----------|
| Ground truth | Basic | 838 | 0.000 | 0.001 | 0.001 | 0.003 | 0 | 32.42 |
| Ground truth | Robust | 677 | 0.000 | 0.001 | 0.000 | 0.003 | 0 | 9.99 |
| Odometry | Basic | 793 | 1.037 | 2.508 | 1.634 | 7.594 | 763 | 32.92 |
| Odometry | Robust | 583 | 0.765 | 1.560 | 1.002 | 5.091 | 471 | 9.56 |

Also **computational time** drops with the robust aggregation: from ~33 s to ~10 s. **About 70% less**.

**Observations:**

- With ground-truth poses, both estimators achieve very high accuracy (maximum error of 3 mm), once again suggesting that the mathematical model is correct;
- With odometry poses, the reconstruction error is substantially larger;
- The robust estimator improves the odometry-based reconstruction: the median error decreases from 1.037 m to 0.765 m (approximately 26%);
- The robust estimator reconstructs fewer landmarks, most likely due to the frame-gap restriction (a landmark seen only in frames closer than `min_gap` or farther than `max_gap` gets no estimate), since the ray-separation filter should reject almost nothing when the poses are exact;
- The two estimators are evaluated on different sets of landmarks (793 vs 583 with odometry), so part of the improvement of the robust version may come from discarding the hardest landmarks.

These results suggest that odometry inaccuracies are the main limitation of the initial map. Robust filtering improves the estimates but cannot compensate for systematic errors in the camera poses.

![Estimated map triangulation](figures/estimate_map_triang.png)
Map showing landmarks estimation and the error wrt ground truth. The estimate has been done with the robust function, pruning less valuable estimations.

### Aggregated landmark estimation (least squares)

The following results were obtained by evaluating the least squares estimation against `world.dat`, with **odometry poses** (`test_landmarks_ls.m`). The initial guess (closest point to all the viewing rays) is evaluated on the same landmarks as the refined map.

200 poses, 796 landmarks initialized (of the 888 observed), 19,488 measurements. After the depth check, 510 landmarks are kept.

| Poses | Stage | Landmarks | Median error (m) | 90th percentile (m) | RMSE (m) | Maximum error (m) | Error > 0.5 m | Time (s) |
|-------|-------|-----------|-----------------|--------------------|----------|-------------------|----------------|----------|
| Odometry | Initial guess | 510 | 1.236 | 3.297 | 2.152 | 8.582 | 503 | - |
| Odometry | Refined (least squares) | 510 | 1.164 | 2.992 | 1.942 | 7.594 | 494 | 37.57 |

The time is that of the solver only (the initial guess is not included). The ground-truth run of the least squares estimation is not reported.

![Estimated map LS](figures/estimate_map_ls.png)
Map showing landmarks estimation and the error wrt ground truth.

**Observations:**

- The optimization behaves as expected: the reprojection error (chi) decreases from about 1.2e7 to 9.9e6 and converges in about 8 iterations, while the number of inliers increases from about 17,275 to 17,694 (of 19,488 measurements);
- The refinement improves the initial guess only slightly: median error from 1.236 m to 1.164 m (about 6%), 90th percentile from 3.297 m to 2.992 m, maximum from 8.582 m to 7.594 m;
- The depth check discards 286 of the 796 landmarks (36%). Before it, a few landmarks with almost no parallax ended up tens of meters away after the optimization (errors up to about 50 m, RMSE going from 2.63 m for the guess to 3.68 m after least squares over the 796 landmarks), so the check is important for this method;
- With the poses fixed, least squares finds the landmarks that best explain the pixels given the (wrong) camera poses, so the error stays at the scale of the odometry error: 494 of the 510 landmarks are more than 0.5 m from the ground truth;
- The solver takes about 38 s because the system is solved as a dense matrix.

### Comparison: triangulation vs least squares

Both methods evaluated against `world.dat` with **odometry poses**, using the same metrics (`report_landmarks.m`). For least squares, the initial guess (closest point to all the viewing rays) is evaluated on the same landmarks as the refined map.

| Method | Landmarks | Median error (m) | 90th percentile (m) | RMSE (m) | Maximum error (m) | Error > 0.5 m | Time (s) |
|--------|-----------|-----------------|--------------------|----------|-------------------|----------------|----------|
| Triangulation (basic) | 793 | 1.037 | 2.508 | 1.634 | 7.594 | 763 | 32.92 |
| Triangulation (robust) | 583 | 0.765 | 1.560 | 1.002 | 5.091 | 471 | 9.56 |
| Least squares (initial guess) | 510 | 1.236 | 3.297 | 2.152 | 8.582 | 503 | - |
| Least squares (refined) | 510 | 1.164 | 2.992 | 1.942 | 7.594 | 494 | 37.57 |

The least squares run starts from 796 landmarks (of the 888 observed) and keeps 510 after the depth check. Its time is that of the solver only (the initial guess is not included). The dataset has 1000 landmarks, 888 of them observed.

![Estimated map LS](figures/estimate_map_overlap.png)
Full and overlapped map from both methods' landmark estimation. Useful to compare the behaviors but the singular maps are far more interpretable. 

**Observations:**

- The least squares optimization works as expected: the reprojection error (chi) decreases and converges in about 8 iterations, and the number of inliers increases;
- It improves its own initial guess, but only slightly: median error from 1.236 m to 1.164 m (about 6%), 90th percentile from 3.297 m to 2.992 m, maximum from 8.582 m to 7.594 m;
- In absolute terms, the robust triangulation gives the lowest errors (median 0.765 m), and least squares is not better than the basic triangulation either. A possible explanation is that least squares uses all the observations of a landmark, including frames far apart in time where the accumulated odometry error is largest, while the robust triangulation only combines frames within a limited gap;
- With the poses fixed, least squares finds the landmarks that best explain the pixels given the (wrong) camera poses, so it cannot correct the odometry error. This suggests that the error is dominated by the poses and not by the aggregation method;
- Least squares is also the slowest, because the system is solved as a dense matrix; the robust triangulation is about 4 times faster;
- The landmark sets differ (583 vs 510 landmarks), so the comparison is not exact: a comparison restricted to the landmarks reconstructed by both methods has not been reported yet. Least squares with ground-truth poses is not included in the table.

## Next (final?) step
1. **Implement SLAM optimization (Bundle Adjustment / Least Squares)**, using the odometry poses and the initial landmark estimates as initialization and the pixel observations as measurements.