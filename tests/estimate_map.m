source "load_data.m";
source "init_landmarks.m";

data_folder = "assignment/data";
D = load_all(data_folder, "trajectory.dat");

% robust triangulation estimation
[ids_robust, P_robust] = estimateLandmarksRobust(D, false, 0.05, 5, 30, 0.05);

[found_robust, loc_robust] = ismember(ids_robust, D.world(:,1));
G_robust = D.world(loc_robust(found_robust), 2:4)';
P_robust_plot = P_robust(:, found_robust);

% Keep the trajectories from the original dataset for both figures.
traj_gt   = D.traj(:,5:6);
traj_odom = D.traj(:,2:3);

% least squares estimation
source "tests/test_landmarks_ls.m";

% test_landmarks_ls.m leaves:
%   landmark_ids : original landmark IDs corresponding to XL columns
%   XL           : refined 3D landmarks
%   keep         : landmarks passing the depth check
%   D            : dataset (reloaded by the test script)

[found_ls, loc_ls] = ismember(landmark_ids(keep), D.world(:,1));
G_ls = D.world(loc_ls(found_ls), 2:4)';
P_ls_plot = XL(:, keep);
P_ls_plot = P_ls_plot(:, found_ls);

% Remove diagnostic figures created inside test_landmarks_ls.m.
close all;

% robust triangulation map
figure(1); clf; hold on; grid on; axis equal;
plot(traj_gt(:,1), traj_gt(:,2), 'k-', "linewidth", 1.5);
plot(traj_odom(:,1), traj_odom(:,2), 'm-', "linewidth", 1.5);
plot(G_robust(1,:), G_robust(2,:), 'g*');
plot(P_robust_plot(1,:), P_robust_plot(2,:), 'ro');
if (!isempty(P_robust_plot))
  plot([P_robust_plot(1,:); G_robust(1,:)], ...
       [P_robust_plot(2,:); G_robust(2,:)], 'r-');
endif
legend("gt trajectory", "odom trajectory", "gt landmarks", ...
       "robust estimates", "location", "best");
title("Map from robust triangulation estimation");
xlabel("x [m]"); ylabel("y [m]");

% LS map
figure(2); clf; hold on; grid on; axis equal;
plot(traj_gt(:,1), traj_gt(:,2), 'k-', "linewidth", 1.5);
plot(traj_odom(:,1), traj_odom(:,2), 'm-', "linewidth", 1.5);
plot(G_ls(1,:), G_ls(2,:), 'g*');
plot(P_ls_plot(1,:), P_ls_plot(2,:), 'bo');
if (!isempty(P_ls_plot))
  plot([P_ls_plot(1,:); G_ls(1,:)], ...
       [P_ls_plot(2,:); G_ls(2,:)], 'b-');
endif
legend("gt trajectory", "odom trajectory", "gt landmarks", ...
       "LS estimates", "location", "best");
title("Map from least-squares estimation");
xlabel("x [m]"); ylabel("y [m]");

