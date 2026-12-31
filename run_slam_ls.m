1;
% run_slam.m -- planar SLAM with the course Total Least Squares code.
% Leaves: XR_slam (4x4xN robot poses, SE(2)), XL_slam, ids_slam, poses_slam (Nx3: x y theta),
%         t_slam, slam_stats.

######################################## COURSE CODE ########################################
source "planar_slam_ls.m";                        % doTotalLSPlanar
source "assignment/tools/utilities/total_ls/total_least_squares_indices.m";  % linearizeLandmarks
source "assignment/tools/utilities/total_ls/total_least_squares_poses.m";      % linearizePoses
source "assignment/tools/utilities/total_ls/total_least_squares_projections.m"; % linearizeProjections

global K; global image_rows; global image_cols;
global pose_dim; global landmark_dim;
pose_dim = 6;  landmark_dim = 3;

######################################## PARAMETERS ########################################
slam_kernel_threshold = 1e3;
slam_iterations = 10;
slam_damping = 0;
# Parameters taken from the course total_least_squares

######################################## DATA ########################################
K = D.cam.K;  image_rows = D.cam.height;  image_cols = D.cam.width;
T_rc = D.cam.T_rc;
num_poses = numel(D.meas);

# state: camera poses in the world, T_wc = T_wr * T_rc (as in run_landmarks_ls.m)
XR_start = zeros(4,4,num_poses);
for (pose_num = 1:num_poses)
  if (use_gt) p = D.meas(pose_num).gt; else p = D.meas(pose_num).odom; endif
  XR_start(:,:,pose_num) = v2t([p(1); p(2); 0; 0; 0; p(3)]) * T_rc;
endfor

# starting landmarks: the map estimated before
ids_slam = ids_map(:)';
XL_guess = P_map;
num_landmarks = columns(XL_guess);
maxid = max(ids_slam);
for (pose_num = 1:num_poses), maxid = max([maxid; D.meas(pose_num).pts(:,2)]); endfor
lm_index = zeros(1, maxid+1);  lm_index(ids_slam+1) = 1:num_landmarks;

######################################## PROJECTION MEASUREMENTS ########################################
Zp = zeros(2,0);  projection_associations = zeros(2,0);
for (pose_num = 1:num_poses)
  P = D.meas(pose_num).pts;
  for (j = 1:rows(P))
    li = lm_index(P(j,2)+1);
    if (li > 0)
      Zp(:,end+1) = P(j,3:4)';
      projection_associations(:,end+1) = [pose_num; li];
    endif
  endfor
endfor

######################################## POSE MEASUREMENTS ########################################
# odometry: relative motion between consecutive poses (as in TotalLeastSquares.m)
num_pose_measurements = num_poses-1;
Zr = zeros(4,4,num_pose_measurements);
pose_associations = zeros(2,num_pose_measurements);
for (pose_num = 1:num_poses-1)
  Xi = XR_start(:,:,pose_num);
  Xj = XR_start(:,:,pose_num+1);
  pose_associations(:,pose_num) = [pose_num; pose_num+1];
  Zr(:,:,pose_num) = inv(Xi)*Xj;
endfor

# no 3D landmark measurements: we only have pixels
Zl = zeros(3,0);  landmark_associations = zeros(2,0);
printf("SLAM: poses %d, landmarks %d, pixel measurements %d\n", num_poses, num_landmarks, columns(Zp));

############################## CALL SOLVER ##############################
XR = XR_start;  XL = XL_guess;
slam_stats.chi_projections = [];  slam_stats.chi_poses = [];  slam_stats.inliers = [];
tic;

[XR, XL, chi_p, ninl_p, chi_r, ninl_r, H, b] = doTotalLSPlanar(XR, XL, ...
      Zp, projection_associations, Zr, pose_associations, ...
      num_poses, num_landmarks, slam_iterations, slam_damping, slam_kernel_threshold);
printf("results: chi proj %.4e -> %.4e, chi poses %.4e, inliers %d/%d\n", ...
        chi_p(1), chi_p(end), chi_r(end), ninl_p(end), columns(Zp));
slam_stats.chi_projections = [slam_stats.chi_projections chi_p];
slam_stats.chi_poses       = [slam_stats.chi_poses chi_r];
slam_stats.inliers         = [slam_stats.inliers ninl_p];

t_slam = toc;

# robot poses in the world: T_wr = T_wc * inv(T_rc)
XL_slam = XL;
T_cr = inv(T_rc);
XR_slam = zeros(4,4,num_poses);  poses_slam = zeros(num_poses,3);
for (pose_num = 1:num_poses)
  XR_slam(:,:,pose_num) = XR(:,:,pose_num) * T_cr;
  T = XR_slam(:,:,pose_num);
  poses_slam(pose_num,:) = [T(1,4) T(2,4) atan2(T(2,1),T(1,1))];
endfor