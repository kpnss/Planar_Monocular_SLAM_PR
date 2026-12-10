1;
source "load_data.m";
source "init_landmarks.m";

function report(name, D, ids, P)
  [~, loc] = ismember(ids, D.world(:,1));
  e = sqrt(sum((P - D.world(loc,2:4)').^2, 1));
  printf("%-14s median %.3f mean %.3f  max %.3f  >0.5m: %d of %d\n", name, median(e), mean(e),max(e), sum(e>0.5), numel(e));
endfunction

D = load_all("assignment/data", "trajectory.dat");

% ground-truth poses
tic;
[ids, P] = estimateLandmarks(D, true, 0.05);
report("all gt", D, ids, P);
printf("time taken: %.3f seconds\n", toc);
tic;
[ids, P] = estimateLandmarksRobust(D, true, 0.05, 5, 30, 0.05);
report("robust gt", D, ids, P);
printf("time taken: %.3f seconds\n", toc);

% odometry poses
tic;
[ids, P] = estimateLandmarks(D, false, 0.05);
report("all odom", D, ids, P);
printf("time taken: %.3f seconds\n", toc);
tic;
[ids, P] = estimateLandmarksRobust(D, false, 0.05, 5, 30, 0.05);
report("robust odom", D, ids, P);
printf("time taken: %.3f seconds\n", toc);