# Planar Monocular SLAM

Project for the Probabilistic Robotics course (prof. Giorgio Grisetti, Sapienza University of Rome).
It concerns a SLAM algorithm for a differential-drive robot equipped with a monocular camera.
All code is written for **GNU Octave**.

## Status

Done so far (9/12/26): **initial landmark estimation by triangulation** (first method suggested for the first task of the project).
Given the robot poses (odometry or ground truth) and the pixel measurements of a landmark in two
frames, the code computes the landmark's 3D position in the world frame.

Not done yet: combining more views per landmark, and the SLAM optimization (bundle adjustment/LS).

## Data

Files in `assignment/data/`:

| File | Content |
|------|---------|
| `camera.dat` | camera matrix `K`, camera-to-robot transform `T_rc`, `z_near`, `z_far`, image size |
| `world.dat` | ground-truth landmarks `id x y z` (used only for evaluation) |
| `trajectory.dat` | per frame: odometry pose `[x y theta]` and ground-truth pose `[x y theta]` |
| `meas-XXXXX.dat` | per frame: `seq`, `gt_pose`, `odom_pose` and the observed points (landmark id and pixel coordinates) |

200 frames, 1000 landmarks, 888 of which are observed at least once and 838 at least twice. 

## Files

| File | Origin | Description |
|------|--------|-------------|
| `load_data.m` | Loads camera, world, trajectory and measurements (`load_all`); `group_by_landmark` lists the observations of each landmark |
| `triangulation.m` | `pose2T`: planar pose `[x y theta]` to 4x4 transform. `triangulatePair`: triangulates all landmarks seen in two frames |
| `camera_model.m` | `backProject` (pixel to unit ray). Not used by the current pipeline |
| `epipolar.m` | course material (small change to store landmarks' ids found) | Triangulation and epipolar geometry functions, see below |
| `assignment/tools/utilities/geometry_helpers_3d.m` | course material | `v2t`, `skew` and other 3D helpers |
| `test_loader.m` | Checks the data loader |
| `test_triangulation.m` | Quick triangulation check against `world.dat` |
| `test_triangulation_2.m` | Full evaluation: ids, frames, counts, several pairs |

## What was reused from the course material

**`epipolar.m` (provided by the professor):**

- **`triangulatePoint`**: finds the point closest to two rays (least squares on the two ray
  parameters, returns the midpoint and the distance between the rays). Used unchanged.
- **`triangulatePoints`**: runs `triangulatePoint` on a batch of matching pixels, given the camera
  matrix `K` and the relative transform `X` between the cameras. **Modification:** it now also
  returns `ok_idx`, the indices of the input points that were triangulated successfully, and trims
  `P` and `errors` to the successful points. Without this the results cannot be matched back to
  landmark ids.
- **`projectPoints`**: projects 3D points onto the image. The original used independent variables
  (`cam_height`, `cam_width`), so I modified it by passing my image size as arguments. It's not used so far.

**`geometry_helpers_3d.m`:** `v2t` builds the 4x4 transform of a planar pose, `skew` is needed by
`epipolar.m`.

## What was added

`triangulatePair(D, i, j, use_gt, min_base)` in `triangulation.m`:

1. Takes the pose of frames `i` and `j` (ground truth or odometry);
2. Builds the camera-to-world transforms `T_wc = T_wr * T_rc`, using `v2t`;
3. Computes the relative transform `X = inv(T_wc_j) * T_wc_i` (camera i to camera j);
4. Skips the pair if the baseline is smaller than `min_base` (happened in testing for adjacent frames 50 and 51 
   where relative displacement was just 5cm and rays did not meet);
5. Finds the landmark ids visible in both frames with `intersect`, keeping the pixel order
   consistent with the ids;
6. Calls the professor's `triangulatePoints`;
7. Keeps points whose depth is between `z_near` and `z_far`;
8. Converts the points from camera i frame to the world frame and returns them with their ids. 
   Also returns the distance between the closest points on the two rays.

## Pipeline
For each pair of observations, triangulatePair() matches landmarks by ID and calls triangulatePoints() to estimate their 3D positions from the corresponding image measurements and camera poses. The resulting points are then transformed into the world coordinate frame.

## Tests

- **`test_loader.m`**: checks that there are 200 measurements and trajectory rows, and that the
  poses in the measurement files match `trajectory.dat`;
- **`test_triangulation.m`**: triangulates one pair and compares to `world.dat`;
- **`test_triangulation_2.m`**:
  1. *Ids*: `world.dat` and the measurements use the same numbering, and every measured id exists
     in `world.dat`;
  2. *Frames*: odometry and ground truth start in the same frame (difference about 2 mm at frame
     1); odometry then drifts up to about 1.2 m;
  3. *Pairs*: for several frame pairs, triangulates with ground-truth and with odometry poses and
     reports shared vs triangulated landmarks and median / 90th percentile / max 3D error.

## Results

| Poses | Median error |
|-------|--------------|
| Ground truth | 1e-5 to 6e-4 m |
| Odometry | 0.3 to 1.1 m |

- With ground-truth poses the error is under a millimeter on all tested pairs, so the geometry and
  the frame conventions seem correct. The error might be just some pixel rounding.
- With odometry the error is much larger and grows with drift. This is what the SLAM optimization
  has to solve.
- Consecutive frames (e.g. 50 and 51) have too small a baseline and are skipped. A larger gap gives
  better depth but fewer shared landmarks (45 shared for a gap of 9 frames, 7 for a gap of 40).

## Next steps

- Triangulate each landmark from several well-separated pairs and combine the estimates (median or
  robust average) to get initial landmark positions;
- Implement the SLAM optimization.