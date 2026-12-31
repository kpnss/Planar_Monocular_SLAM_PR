1;
% tests/test_slam.m -- SLAM result against the ground truth (README formulas, SE(2))

function [rot_rmse, trans_rmse] = evaluatePoses(XR, XR_gt)      % 4x4xN robot poses
  n = size(XR,3);
  rot = zeros(1,n-1);  trans = zeros(3,n-1);
  for t = 1:n-1
    rel   = inv(XR(:,:,t))    * XR(:,:,t+1);
    rel_g = inv(XR_gt(:,:,t)) * XR_gt(:,:,t+1);
    err   = inv(rel) * rel_g;                  % error_T of the README
    rot(t)     = atan2(err(2,1), err(1,1));
    trans(:,t) = err(1:3,4);
  endfor
  rot_rmse   = sqrt(mean(rot.^2));
  trans_rmse = sqrt(mean(sum(trans.^2, 1)));
endfunction

use_gt = false;  use_triangulation = false;  do_slam = true;   % or use_triangulation = true
source "main.m";
source "tests/report_landmarks.m";

num_poses = numel(D.meas);
XR_odo = zeros(4,4,num_poses);  XR_gt = zeros(4,4,num_poses);
for t = 1:num_poses
  p = D.meas(t).odom;  XR_odo(:,:,t) = v2t([p(1); p(2); 0; 0; 0; p(3)]);
  p = D.meas(t).gt;    XR_gt(:,:,t)  = v2t([p(1); p(2); 0; 0; 0; p(3)]);
endfor
[rot_o, tr_o] = evaluatePoses(XR_odo,  XR_gt);
[rot_s, tr_s] = evaluatePoses(XR_slam, XR_gt);
printf("\nPose delta error:  rotation RMSE    odometry %.5f rad -> SLAM %.5f rad\n", rot_o, rot_s);
printf("                   translation RMSE odometry %.5f m   -> SLAM %.5f m\n", tr_o, tr_s);

reportHeader();
report("map before SLAM", D, ids_map,  P_map,    t_map);
report("map after SLAM",  D, ids_slam, XL_slam,  t_slam);

figure(1);
gt = vertcat(D.meas.gt);  odo = vertcat(D.meas.odom);
plot(gt(:,1), gt(:,2), 'g-', "linewidth", 2); hold on;
plot(odo(:,1), odo(:,2), 'r-', "linewidth", 2);
plot(poses_slam(:,1), poses_slam(:,2), 'b-', "linewidth", 2);
legend("ground truth", "odometry", "SLAM"); title("Trajectory (top view)"); axis equal; grid;

figure(2);
semilogy(slam_stats.chi_projections + slam_stats.chi_poses, 'r-', "linewidth", 2);
title("chi2 (all factors)"); xlabel("iteration"); grid;