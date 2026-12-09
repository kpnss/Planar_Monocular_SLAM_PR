1;

source("load_data.m");

D = load_all("assignment/data", "trajectory.dat");

% Check number of measurements and trajectory rows
assert(numel(D.meas) == 200);
assert(rows(D.traj) == 200);

% Check measurement poses against trajectory
for t = 1:numel(D.meas)
    seq = D.meas(t).seq;
    idx = find(D.traj(:,1) == seq);

    assert(numel(idx) == 1);
    assert(max(abs(D.meas(t).odom - D.traj(idx,2:4))) < 1e-12);
    assert(max(abs(D.meas(t).gt - D.traj(idx,5:7))) < 1e-12);
end

% Check landmark grouping
LM = group_by_landmark(D);

printf("Loaded %d measurements\n", numel(D.meas));
printf("Landmarks observed at least twice: %d\n", sum(LM.count >= 2));

disp("All dataloader tests passed!");