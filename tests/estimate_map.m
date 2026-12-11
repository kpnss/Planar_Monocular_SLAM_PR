
source "init_landmarks.m";
source  "load_data.m";

D = load_all("assignment/data", "trajectory.dat");
[ids, P] = estimateLandmarksRobust(D, false, 0.05, 5, 30, 0.05);

[~, loc] = ismember(ids, D.world(:,1));
G = D.world(loc, 2:4)';                           % ground truth of the same landmarks

figure; hold on; grid on; axis equal;
plot(D.traj(:,5), D.traj(:,6), 'k-');             % gt trajectory
plot(D.traj(:,2), D.traj(:,3), 'm-');             % odometry trajectory
plot(G(1,:), G(2,:), 'g*');                       % ground-truth landmarks
plot(P(1,:), P(2,:), 'ro');                       % estimated landmarks
plot([P(1,:); G(1,:)], [P(2,:); G(2,:)], 'r-');   % error segments
legend("gt trajectory", "odom trajectory", "gt landmarks", "estimated landmarks");
title("Top view of the initial map");