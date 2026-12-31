% main.m -- Planar Monocular SLAM. Run it from the project root.
% Every option can be set before calling (e.g. from a test); the defaults are below.

%% ------------------------------ options ------------------------------
use_gt = false;                   % true: ground-truth poses (sanity check only)
use_triangulation = true;           % true: triangulation, false: least squares
data_folder = "assignment/data"; 

% triangulation parameters (the ones of the README results)
min_base = 0.05;    
min_gap = 5;        
max_gap = 30;       
max_ray_gap = 0.05; 

% least squares parameters (read by run_landmarks_ls.m)
damping = 0;     
num_iterations = 15; 
min_rcond = 1e-4;   
kernel_threshold = 1e4;    % squared pixels (~1e2 with gt poses)

%% ------------------------------ code ------------------------------
source "load_data.m";
source "init_landmarks.m";

D = load_all(data_folder, "trajectory.dat");
if use_gt, disp("poses: GROUND TRUTH"); else disp("poses: odometry"); endif

%% landmark map: ids_map (landmark ids) and P_map (3xN positions in the world frame)
tic;
if use_triangulation
  [ids_map, P_map] = estimateLandmarksRobust(D, use_gt, min_base, min_gap, max_gap, max_ray_gap);
  % basic version (all pairs, slow): [ids_map, P_map] = estimateLandmarks(D, use_gt, min_base);
else
  source "run_landmarks_ls.m";           % leaves landmark_ids, XL, keep, ... in the workspace
  ids_map = landmark_ids(keep);
  P_map   = XL(:,keep);
endif
t_map = toc;
if use_triangulation
  method = "triangulation";
else
  method = "least squares";
endif
printf("%d landmarks estimated (%s, %.1f s)\n", numel(ids_map), method, t_map);

%% SLAM: bundle adjustment (next step)

source "run_slam_ls.m";                   % leaves XR_slam, XL_slam, ids_slam, poses_slam, t_slam
printf("SLAM done in %.1f s\n", t_slam);