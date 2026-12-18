1;
source "load_data.m";
source "init_landmarks.m";
source "tests/report_landmarks.m";

D = load_all("assignment/data", "trajectory.dat");

printf("\nTriangulation, ground-truth poses\n");
reportHeader();
tic; [ids, P] = estimateLandmarks(D, true, 0.05);                       t = toc;
report("all gt", D, ids, P, t);
tic; [ids, P] = estimateLandmarksRobust(D, true, 0.05, 5, 30, 0.05);    t = toc;
report("robust gt", D, ids, P, t);

printf("\nTriangulation, odometry poses\n");
reportHeader();
tic; [ids, P] = estimateLandmarks(D, false, 0.05);                      t = toc;
report("all odom", D, ids, P, t);
tic; [ids, P] = estimateLandmarksRobust(D, false, 0.05, 5, 30, 0.05);   t = toc;
report("robust odom", D, ids, P, t);