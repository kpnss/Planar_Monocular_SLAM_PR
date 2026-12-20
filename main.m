% main.m -- Planar Monocular SLAM. Run it from the project root.
% Every option can be set before calling (e.g. from a test); the defaults are below.

%% ------------------------------ options ------------------------------
if !exist("use_gt"),            use_gt = false;                  endif   % true: ground-truth poses (sanity check only)
if !exist("use_triangulation"), use_triangulation = true;        endif   % true: triangulation, false: least squares
if !exist("data_folder"),       data_folder = "assignment/data"; endif

% triangulation parameters (the ones of the README results)
if !exist("min_base"),    min_base = 0.05;    endif
if !exist("min_gap"),     min_gap = 5;        endif
if !exist("max_gap"),     max_gap = 30;       endif
if !exist("max_ray_gap"), max_ray_gap = 0.05; endif

% least squares parameters (read by run_landmarks_ls.m)
if !exist("damping"),          damping = 1e-3;     endif
if !exist("num_iterations"),   num_iterations = 15; endif
if !exist("min_rcond"),        min_rcond = 1e-4;   endif
if !exist("kernel_threshold"), kernel_threshold = 1e4; endif   % squared pixels (~1e2 with gt poses)

%% ------------------------------ code ------------------------------
source "load_data.m";
source "init_landmarks.m";

D = load_all(data_folder, "trajectory.dat");
if use_gt, disp("poses: GROUND TRUTH (sanity check)"); else disp("poses: odometry"); endif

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
% source "ba_planar.m";   % starts from the odometry poses and the landmark map (ids_map, P_map)