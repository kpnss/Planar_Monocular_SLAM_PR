1;
% Overlap of the landmark maps of method A (triangulation) and method B (least squares).
% It runs the method B test first, which leaves D, landmark_ids, XL, keep and use_gt in the
% workspace, then computes method A with the same poses. Run it from the project root.

source "init_landmarks.m";                 % method A: estimateLandmarksRobust
source "tests/test_landmarks_ls.m";        % method B (change the path if needed)
close all;                                 % hide the figures of that test

% method A, same poses as the method B test
[idsA, PA] = estimateLandmarksRobust(D, use_gt, 0.05, 5, 30, 0.05);

% method B, only landmarks that passed the depth check
idsB = landmark_ids(keep);
PB = XL(:,keep);

gt   = reshape([D.meas.gt],   3, [])';     % n x 3
odom = reshape([D.meas.odom], 3, [])';

% view limits from the true map: far outliers are cut, and counted below
% view limits from the true map: far outliers are cut, and counted below
lim = [min(D.world(:,2)) max(D.world(:,2)) min(D.world(:,3)) max(D.world(:,3))] + [-3 3 -3 3];
outside = @(P) sum(P(1,:)<lim(1) | P(1,:)>lim(2) | P(2,:)<lim(3) | P(2,:)>lim(4));
printf("Triangulation: %d landmarks (%d outside the view)\n", numel(idsA), outside(PA));
printf("Least squares: %d landmarks (%d outside the view)\n", numel(idsB), outside(PB));

figure(1);
hold off;

est_ids = union(idsA(:), idsB(:));
is_est  = ismember(D.world(:,1), est_ids);
plot(D.world(~is_est,2), D.world(~is_est,3), '.', "color", [0.8 0.8 0.8], "markersize", 12);  % not estimated
hold on;
plot(D.world(is_est,2),  D.world(is_est,3),  'g*');                                            % true position of the estimated ones

all_pts = vertcat(D.meas.pts);
printf("true %d, observed %d, Triangulation %d, Least squares %d\n", ...
       rows(D.world), numel(unique(all_pts(:,2))), numel(idsA), numel(idsB));

hold on;
plot(PA(1,:), PA(2,:), 'ro');
plot(PB(1,:), PB(2,:), 'b+');
plot(gt(:,1), gt(:,2), 'k-', "linewidth", 2);
plot(odom(:,1), odom(:,2), 'm-', "linewidth", 2);
axis(lim); axis equal; grid on;
legend("not estimated", "true landmarks (estimated ones)", "Triangulation", "Least squares", "gt trajectory", "odometry");
if use_gt
  title("Landmark maps with ground-truth poses (top view)");
else
  title("Landmark maps with odometry poses (top view)");
endif