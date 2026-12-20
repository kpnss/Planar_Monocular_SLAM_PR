1;
% method_b.m  -- driver for method b (rays closed form + pixel LS, poses fixed)
% Same structure as TotalLeastSquares.m. Run it from the project root.

source "load_data.m";
source "init_landmarks_ls.m";   % sources geometry helpers + indices, defines linearizeProjections
source "tests/report_landmarks.m";    % sources report function

global K; global image_rows; global image_cols;
global pose_dim; global landmark_dim;

% ------------------------------------------------------------------
% solver: the counterpart of doTotalLS, restricted to the landmarks.
% The pose rows/columns of H are dropped, so no gauge fixing is needed.
% ------------------------------------------------------------------
function [XL, chi_stats, num_inliers] = doLandmarkLS(XR, XL, Zp, associations, ...
                                                     num_poses, num_landmarks, ...
                                                     num_iterations, damping, kernel_threshold)
  global pose_dim;
  global landmark_dim;
  chi_stats = zeros(1, num_iterations);
  num_inliers = zeros(1, num_iterations);
  idx = pose_dim*num_poses + (1 : landmark_dim*num_landmarks);   % landmark part of the system
  for (iteration = 1:num_iterations)
    [H, b, chi_, num_inliers_] = linearizeProjections(XR, XL, Zp, associations, ...
                                                      num_poses, num_landmarks, kernel_threshold);
    chi_stats(iteration) = chi_;
    num_inliers(iteration) = num_inliers_;
    dx = -((H(idx,idx) + damping*eye(numel(idx))) \ b(idx));
    XL += reshape(dx, landmark_dim, num_landmarks);              % boxPlus for landmarks
  endfor
endfunction

######################################## PARAMETERS ########################################
if !exist("use_gt"),           use_gt = false;                  endif   % true: ground-truth poses
if !exist("data_folder"),      data_folder = "assignment/data"; endif
if !exist("damping"),          damping = 1e-3;                  endif
if !exist("kernel_threshold"), kernel_threshold = 1e4;          endif   % squared pixels (~1e2 with gt poses)
if !exist("num_iterations"),   num_iterations = 15;             endif
if !exist("min_rcond"),        min_rcond = 1e-4;                endif

######################################## LOAD DATA ########################################
D = load_all(data_folder, "trajectory.dat");
K = D.cam.K;  image_rows = D.cam.height;  image_cols = D.cam.width;
num_poses = numel(D.meas);

######################################## CAMERA POSES ########################################
# camera pose in the world: T_wc = T_wr * T_rc
XR = zeros(4,4,num_poses);
for (pose_num = 1:num_poses)
  if (use_gt) p = D.meas(pose_num).gt; else p = D.meas(pose_num).odom; endif
  XR(:,:,pose_num) = v2t([p(1); p(2); 0; 0; 0; p(3)]) * D.cam.T_rc;
endfor

############################## GENERATION OF (WRONG) INITIAL GUESS ##############################
# for each landmark: the point closest to all its viewing rays
iK = inv(K);
maxid = 0;
for (pose_num = 1:num_poses), maxid = max([maxid; D.meas(pose_num).pts(:,2)]); endfor
A = zeros(3,3,maxid+1);  bb = zeros(3,maxid+1);  nobs = zeros(1,maxid+1);
for (pose_num = 1:num_poses)
  R = XR(1:3,1:3,pose_num);  c = XR(1:3,4,pose_num);
  P = D.meas(pose_num).pts;
  for (j = 1:rows(P))
    k = P(j,2) + 1;                                   % landmark ids start at 0
    d = R * iK * [P(j,3:4)'; 1];  d /= norm(d);
    M = eye(3) - d*d';
    A(:,:,k) += M;  bb(:,k) += M*c;  nobs(k)++;
  endfor
endfor
landmark_ids = [];  XL_guess = zeros(3,0);
for (k = 1:maxid+1)
  if (nobs(k) >= 2 && rcond(A(:,:,k)) > min_rcond)
    landmark_ids(end+1) = k-1;
    XL_guess(:,end+1) = A(:,:,k) \ bb(:,k);
  endif
endfor
num_landmarks = numel(landmark_ids);
lm_index = zeros(1, maxid+1);  lm_index(landmark_ids+1) = 1:num_landmarks;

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
printf("poses %d, landmarks %d (of %d observed), measurements %d\n", ...
       num_poses, num_landmarks, sum(nobs>0), columns(Zp));

############################## GROUND TRUTH (evaluation and plots only) ##############################
[found, loc] = ismember(landmark_ids, D.world(:,1));
XL_true = D.world(loc(found), 2:4)';

############################## CALL SOLVER ##############################
XR_before = XR;
tic;
[XL, chi_stats_p, num_inliers_p] = doLandmarkLS(XR, XL_guess, Zp, projection_associations, ...
                                                 num_poses, num_landmarks, ...
                                                 num_iterations, damping, kernel_threshold);
t_ls = toc;
############################## EVALUATION ##############################
# depth check: every camera that observed a landmark must see the estimate inside [z_near, z_far]
p = projection_associations(1,:);
l = projection_associations(2,:);
Zax = squeeze(XR(1:3,3,p));
C   = squeeze(XR(1:3,4,p));
depth = sum(Zax .* (XL(:,l) - C), 1);
keep = true(1, num_landmarks);
keep(l(depth <= D.cam.z_near | depth >= D.cam.z_far)) = false;
kf = keep(found);