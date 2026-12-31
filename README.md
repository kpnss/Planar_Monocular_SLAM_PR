# Planar Monocular SLAM

Project for the Probabilistic Robotics course (Prof. Giorgio Grisetti, Sapienza University of Rome).

The project implements a planar SLAM algorithm for a differential-drive robot equipped with a monocular camera. All code is written in **Octave**.

The pipeline includes landmark initialization through pairwise triangulation or pixel-based least squares, followed by a joint SLAM optimization that refines the robot poses and 3D landmark positions.

## Status

**Implemented:**
- Data loading and camera model;
- Landmark estimation through pairwise triangulation;
- Robust aggregation of multiple triangulation estimates for each landmark;
- Landmark estimation with least squares on pixel measurements, keeping camera poses fixed;
- Joint planar SLAM optimization using odometry constraints and pixel reprojection measurements;
- Evaluation and comparison of the initial landmark maps using ground-truth and odometry poses.

**Current SLAM implementation:**

The SLAM optimization jointly estimates the robot trajectory and the 3D landmark positions. It combines:
- Relative-pose constraints from odometry;
- Pixel reprojection constraints from the camera measurements.

The first pose is fixed to remove gauge freedom. The optimization is planar: the robot's x, y and yaw are optimized, while z, roll and pitch are kept fixed.

The SLAM implementation is present in the repository. Further evaluation and tuning of the joint optimization can be carried out using the available dataset and scripts.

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

Landmark IDs are provided in the measurements, so no data association is required.

## Files

| File | Content |
|------|---------|
| `main.m` | Main entry point. Loads the dataset, initializes the landmarks and runs the joint SLAM optimization. |
| `load_data.m` | `load_all` loads camera, world, trajectory and measurements; `group_by_landmark` lists the observations of each landmark. |
| `triangulation.m` | `pose2T` and `triangulatePair` for pairwise landmark triangulation. |
| `init_landmarks.m` | Triangulation-based landmark estimation: `estimateLandmarks` and `estimateLandmarksRobust`. |
| `run_landmarks_ls.m` | Initializes landmarks from all their pixel observations, keeping camera poses fixed. |
| `run_slam_ls.m` | Builds and solves the joint SLAM problem using odometry and pixel measurements. |
| `planar_slam_ls.m` | Planar SLAM least-squares implementation, including the total least-squares solver and linearization functions. |
| `epipolar.m` | Course material with small modifications. Contains triangulation, projection and epipolar geometry functions. |
| `assignment/tools/utilities/geometry_helpers_3d.m` | Course material: `v2t`, `skew` and other 3D helpers. |
| `assignment/tools/utilities/total_least_squares_indices.m` | Course material: `poseMatrixIndex` and `landmarkMatrixIndex`. |
| `tests/` | Tests and evaluation scripts. |
| `figures/` | Figures generated for landmark-map visualization and comparison. |

## What was reused from the course material

### `epipolar.m`

Provided by the professor.

- **`triangulatePoint`**: finds the closest points on two rays (least squares on the two ray parameters), returns their midpoint and the distance between the rays. Used unchanged.
- **`triangulatePoints`**: applies `triangulatePoint` to a batch of matching pixels, given the camera matrix `K` and the relative transformation `X` between the cameras.

  **Modification:** it also returns `ok_idx`, the indices of the input points that were triangulated successfully, and reduces `P` and `errors` to successful points. This allows the resulting estimates to be matched back to their landmark IDs.

- **`projectPoints`**: projects 3D points onto the image. The original implementation used undefined variables (`cam_height`, `cam_width`), so it was modified to receive the image size as arguments.

### `geometry_helpers_3d.m`

Provided by the professor.

- `v2t` builds a 4x4 transformation matrix;
- `skew` is used by `epipolar.m` and by the Jacobians of the least-squares files.

### Least squares and total least squares

The landmark and SLAM least-squares implementations are inspired by the professor's files:
- `total_least_squares_projections.m`;
- `total_least_squares.m`;
- `total_least_squares_indices.m`.

The original structure and naming conventions are retained where appropriate, with modifications for the planar SLAM problem and the dataset's camera model.

The projection model predicts a pixel from a 3D landmark and a camera pose:

`z_hat = project(K * inv(Xr) * Xl)`

The residual is the difference between the predicted and observed pixel coordinates. Its Jacobians are computed with respect to the camera pose and landmark position.

The implementation also includes:
- Camera intrinsics and image dimensions loaded from the dataset;
- Rejection of points with invalid or non-positive camera depth;
- Robust weighting of pixel reprojection errors;
- Damping in the least-squares optimization;
- A planar pose update that optimizes only x, y and yaw.

## Added files and algorithms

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

The ray separation is the distance between the closest points on the two viewing rays. It is used as a geometric consistency measure.

Triangulation does not project anything: the pixels already exist in the measurement files, and the code back-projects them into rays and intersects the rays.

### Triangulation landmark estimation

`init_landmarks.m` combines the pairwise estimates into one 3D position per landmark. Both versions group the estimates by landmark ID and take their arithmetic mean.

- **`estimateLandmarks(D, use_gt, min_base)`**: triangulates all pairs of frames (19,900 pairs for 200 frames).
- **`estimateLandmarksRobust(D, use_gt, min_base, min_gap, max_gap, max_ray_gap)`**: adds two filters:
  1. Only pairs whose frame gap is between `min_gap` and `max_gap`;
  2. Only points whose ray separation is smaller than `max_ray_gap`.

With `min_gap = 1`, `max_gap = 200` and `max_ray_gap = Inf`, the robust version is equivalent to the basic one.

The output contains the landmark IDs, the initial landmark positions and the number of estimates contributing to each landmark.

### Landmark least-squares estimation

`run_landmarks_ls.m` estimates each landmark from all its observations at once, instead of averaging pairwise triangulation estimates. The camera poses are fixed, using either odometry or ground truth.

The procedure is:

1. **Camera poses:** computes `T_wc = T_wr * T_rc` for every frame;
2. **Initial guess:** for each landmark with at least two observations, computes the point closest to all its viewing rays in closed form. Landmarks whose rays are almost parallel (`rcond < min_rcond`) are rejected;
3. **Measurements:** builds the observed pixel vector `Zp` and the associations `[pose; landmark]`, using the provided landmark IDs;
4. **Optimization:** minimizes pixel reprojection error using a robust kernel and damping;
5. **Depth check:** discards a landmark if its final estimate lies outside `[z_near, z_far]` for any camera that observed it.

This stage optimizes only the landmark positions. Camera poses are treated as constants.

### Joint planar SLAM optimization

`run_slam_ls.m` runs the joint SLAM optimization after landmark initialization.

The state contains:
- The camera poses;
- The 3D landmark positions.

The optimization combines two types of measurements.

**1. Relative odometry constraints**

For consecutive camera poses, the relative transformation is computed from the initial odometry trajectory:

`Zr(:,:,i) = inv(Xi) * Xj`

These constraints connect consecutive poses and provide the motion information for the trajectory.

**2. Pixel reprojection constraints**

The observed pixel coordinates are associated with their camera poses and landmark IDs. The projection model predicts the pixel position of each landmark in the corresponding camera frame.

The difference between predicted and observed pixels provides the reprojection residual used by the optimizer.

**Optimization**

The joint problem is solved by `doTotalLSPlanar`, implemented in `planar_slam_ls.m`.

The solver:
- Linearizes the odometry and pixel reprojection constraints;
- Builds the combined least-squares system;
- Applies damping;
- Solves for the free state increments;
- Updates poses and landmarks iteratively.

The first pose is fixed to remove gauge freedom. For subsequent poses, the z, roll and pitch components are fixed, leaving x, y and yaw free. The landmarks retain their 3D coordinates.

The solver therefore optimizes a planar robot trajectory together with 3D landmark positions.

At the end, the estimated camera poses are converted back to robot poses using the camera-to-robot extrinsic transformation. The main outputs are:

- `XR_slam`: optimized robot poses;
- `XL_slam`: optimized 3D landmark positions;
- `ids_slam`: landmark IDs corresponding to the optimized map;
- `poses_slam`: optimized planar poses `[x y theta]`;
- `t_slam`: SLAM optimization execution time.

### Main entry point

`main.m` is the main script for running the complete pipeline.

It:
1. Loads the dataset;
2. Initializes the landmarks using either robust triangulation or landmark least squares;
3. Runs the joint planar SLAM optimization;
4. Makes the optimized poses and landmark map available in the workspace.

The main configuration options are:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `use_gt` | `false` | Selects ground-truth poses instead of odometry for landmark initialization. |
| `use_triangulation` | `true` | Selects robust triangulation (`true`) or landmark least squares (`false`) for initialization. |
| `data_folder` | `"assignment/data"` | Dataset folder. |

The triangulation initialization parameters are:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `min_base` | `0.05` | Minimum camera baseline. |
| `min_gap` | `5` | Minimum frame separation. |
| `max_gap` | `30` | Maximum frame separation. |
| `max_ray_gap` | `0.05` | Maximum ray separation. |

The landmark least-squares parameters include:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `damping` | `0` | Damping coefficient. |
| `num_iterations` | `15` | Maximum number of iterations. |
| `min_rcond` | `1e-4` | Minimum reciprocal condition number for the ray-intersection initialization. |
| `kernel_threshold` | `1e4` | Robust-kernel threshold. |

The SLAM solver has its own iteration, damping and robust-kernel parameters in `run_slam_ls.m`.

**All the parameters are taken from the course examples.** 

## Depth check

Every observed landmark must be inside the range of the cameras that observed it.

The depth of a landmark with respect to a camera is its distance along the optical axis of the camera (the z axis, which is `pw(3)` once the landmark is expressed in the camera frame):

`depth = (X_landmark - camera_center) . z_axis_of_the_camera`

`z_near` and `z_far` (from `camera.dat`) are the limits of the range in which the camera can see.

A pixel alone does not give the depth, so the check needs a position estimate. It is a consistency test between the estimate and the cameras that measured it. If the estimate is behind one of those cameras, or outside its range, the estimate and the poses disagree (for example, because of wrong odometry or viewing rays with too little parallax).

It is applied where the estimate first becomes available in each method:

- **Triangulation:** in `triangulatePair`, on the estimate of each frame pair, in both cameras of the pair. The final average of a landmark is built only from estimates that passed the check.
- **Landmark least squares:** after optimization, on the final estimate of each landmark, in every camera that observed it. A landmark that fails in any of them is discarded.
- **Joint SLAM:** the projection constraints are linearized using the camera poses and landmark positions in the joint state. Measurements with invalid camera depth or projections are rejected by the projection model.

With ground-truth poses, the depth check should reject almost nothing. With odometry, it removes estimates that are inconsistent with the drifting poses.

## Pipeline

The complete pipeline is:

1. **Load data:** read camera parameters, trajectory, landmark measurements and ground-truth landmarks;
2. **Initialize landmarks:** use either robust pairwise triangulation or landmark least squares;
3. **Build the SLAM problem:** create the pixel observation constraints and relative odometry constraints;
4. **Joint optimization:** optimize robot poses and 3D landmark positions using the planar total least-squares solver;
5. **Extract results:** convert the optimized camera poses back to robot poses and return the optimized trajectory and map.

Ground-truth poses can be selected for landmark initialization to validate the landmark-estimation methods. The default configuration uses odometry.

Ground-truth landmarks from `world.dat` are used for evaluation, never for estimating the map.

## How to run

Run the scripts from the project folder, with the data in `assignment/data/` and the course helpers in `assignment/tools/utilities/`.

To run the complete pipeline:

```bash
octave main.m
```

To select the landmark initialization method, edit the configuration at the beginning of `main.m`:

```matlab
use_gt = false;
use_triangulation = true;
```

- `use_triangulation = true`: initializes landmarks using robust pairwise triangulation;
- `use_triangulation = false`: initializes landmarks using pixel-based landmark least squares;
- `use_gt = false`: uses odometry poses for landmark initialization;
- `use_gt = true`: uses ground-truth poses for landmark initialization.

The joint SLAM optimization is run after either initialization method.

Individual tests and evaluation scripts are available in `tests/`. The landmark-map comparison figures are stored in `figures/`.

## Previous landmark-estimation results

The following results refer to the landmark initialization methods, before the joint SLAM optimization. They are useful as a baseline for evaluating the effect of the joint optimization.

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

Computational time drops with robust aggregation, from approximately 33 s to 10 s (about 70% less).

**Observations:**

- With ground-truth poses, both estimators achieve very high accuracy (maximum error of 3 mm);
- With odometry poses, the reconstruction error is substantially larger;
- The robust estimator improves the odometry-based reconstruction: the median error decreases from 1.037 m to 0.765 m (approximately 26%);
- The robust estimator reconstructs fewer landmarks, most likely due to the frame-gap restriction;
- The two estimators are evaluated on different sets of landmarks (793 vs 583 with odometry), so part of the improvement may come from discarding the hardest landmarks.

These results suggest that odometry inaccuracies are the main limitation of the initial map. Robust filtering improves the estimates but cannot compensate for systematic errors in the camera poses.

![Estimated map triangulation](figures/estimate_map_triang.png)

Map showing landmark estimation and the error with respect to ground truth. The estimate uses the robust function, pruning less valuable estimations.

### Aggregated landmark estimation (least squares)

The following results were obtained by evaluating the least-squares estimation against `world.dat`, with odometry poses. The initial guess (closest point to all the viewing rays) is evaluated on the same landmarks as the refined map.

200 poses, 796 landmarks initialized (of the 888 observed), 19,488 measurements. After the depth check, 510 landmarks are kept.

| Poses | Stage | Landmarks | Median error (m) | 90th percentile (m) | RMSE (m) | Maximum error (m) | Error > 0.5 m | Time (s) |
|-------|-------|-----------|-----------------|--------------------|----------|-------------------|----------------|----------|
| Odometry | Initial guess | 510 | 1.236 | 3.297 | 2.152 | 8.582 | 503 | - |
| Odometry | Refined (least squares) | 510 | 1.164 | 2.992 | 1.942 | 7.594 | 494 | 37.57 |

The time is that of the solver only (the initial guess is not included). The ground-truth run of the least-squares estimation is not reported.

![Estimated map LS](figures/estimate_map_ls.png)

Map showing landmark estimation and the error with respect to ground truth.

**Observations:**

- The optimization behaves as expected: the reprojection error (chi) decreases from about 1.2e7 to 9.9e6 and converges in about 8 iterations, while the number of inliers increases from about 17,275 to 17,694 (of 19,488 measurements);
- The refinement improves the initial guess only slightly: median error from 1.236 m to 1.164 m (about 6%), 90th percentile from 3.297 m to 2.992 m, maximum from 8.582 m to 7.594 m;
- The depth check discards 286 of the 796 landmarks (36%). Before it, a few landmarks with almost no parallax ended up tens of meters away after the optimization;
- With the poses fixed, least squares finds the landmarks that best explain the pixels given the camera poses, so the error stays at the scale of the odometry error;
- The solver takes about 38 s because the system is solved as a dense matrix.

### Comparison: triangulation vs least squares

Both methods evaluated against `world.dat` with odometry poses, using the same metrics.

| Method | Landmarks | Median error (m) | 90th percentile (m) | RMSE (m) | Maximum error (m) | Error > 0.5 m | Time (s) |
|--------|-----------|-----------------|--------------------|----------|-------------------|----------------|----------|
| Triangulation (basic) | 793 | 1.037 | 2.508 | 1.634 | 7.594 | 763 | 32.92 |
| Triangulation (robust) | 583 | 0.765 | 1.560 | 1.002 | 5.091 | 471 | 9.56 |
| Least squares (initial guess) | 510 | 1.236 | 3.297 | 2.152 | 8.582 | 503 | - |
| Least squares (refined) | 510 | 1.164 | 2.992 | 1.942 | 7.594 | 494 | 37.57 |

The least-squares run starts from 796 landmarks (of the 888 observed) and keeps 510 after the depth check. Its time is that of the solver only (the initial guess is not included).

![Estimated map overlap](figures/estimate_map_overlap.png)

Full and overlapped map from both methods' landmark estimation. Useful to compare the behaviors, although the individual maps are more interpretable.

**Observations:**

- The least-squares optimization works as expected: the reprojection error decreases and converges in about 8 iterations, and the number of inliers increases;
- It improves its own initial guess, but only slightly;
- In absolute terms, the robust triangulation gives the lowest errors (median 0.765 m), and least squares is not better than the basic triangulation either;
- With the poses fixed, least squares cannot correct the odometry error. This suggests that the error is dominated by the poses and not by the aggregation method;
- Least squares is also the slowest, because the system is solved as a dense matrix;
- The landmark sets differ, so the comparison is not exact.

## Next steps

The joint planar SLAM implementation is now present. Next steps include:

1. Evaluate the joint optimization against the ground-truth trajectory and landmarks;
2. Compare the optimized trajectory and map with the odometry and the two landmark-initialization methods;
3. Study convergence, reprojection error and the number of inlier measurements;
4. Tune the SLAM iteration count, damping and robust-kernel threshold;
5. Evaluate the effect of using triangulation versus landmark least squares as the initial map.