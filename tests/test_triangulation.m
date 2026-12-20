1;
% Full triangulation test: frame check, counts, id, multiple pairs.

source "load_data.m";
source "triangulation.m";      % also sources epipolar.m and geometry_helpers_3d.m

% ---------------- parameters ----------------
data_folder = "assignment/data";
min_base    = 0.05;            % meters, passed to triangulatePair
tol_gt_med  = 0.05;            % gt poses: median error must be below this (m)
tol_gt_max  = 0.50;            % gt poses: max error must be below this (m)
min_ratio   = 0.5;             % at least this fraction of shared landmarks triangulated
pairs = [1 10; 20 40; 100 110; 1 30; 50 51; 150 190];   % (i,j) some frame indices for testing

% ---------------- helper ----------------
% Evaluates one pair. Talign maps points from the pose frame to the world.frame
% (use eye(4) for gt poses).
function r = evalPair(D, i, j, use_gt, min_base, Talign)
  r.n_shared = numel(intersect(D.meas(i).pts(:,2), D.meas(j).pts(:,2)));
  r.n_tri = 0; r.n_missing = 0;
  r.e = [];                              % fresh every call, so no stale values
  [ids, Pw, err] = triangulatePair(D, i, j, use_gt, min_base);
  r.n_tri = numel(ids);
  if r.n_tri == 0, return; endif

  Pw = Talign(1:3,:) * [Pw; ones(1, columns(Pw))];

  % guarded lookup in world.dat
  [found, loc] = ismember(ids, D.world(:,1));
  r.n_missing = sum(!found);
  Pw  = Pw(:,found);
  gtp = D.world(loc(found), 2:4)';
  r.e = sqrt(sum((Pw - gtp).^2, 1));     % 1xN 3D errors
endfunction

function s = ifelse_str(ok)
  if ok, s = "PASS"; else, s = "FAIL"; endif
endfunction

D = load_all(data_folder, "trajectory.dat");
n = numel(D.meas);
printf("Loaded %d measurements\n\n", n);

% TEST 1: id numbering and lookup guard
disp("--- Test 1: landmark ids ---");
all_ids = [];
for t = 1:n, all_ids = [all_ids; D.meas(t).pts(:,2)]; end
all_ids = unique(all_ids);
printf("world.dat ids: min %d, max %d, rows %d\n", min(D.world(:,1)), max(D.world(:,1)), rows(D.world));
printf("measured ids : min %d, max %d, distinct %d\n", min(all_ids), max(all_ids), numel(all_ids));
assert(numel(unique(D.world(:,1))) == rows(D.world), "duplicate ids in world.dat");
missing = all_ids(!ismember(all_ids, D.world(:,1)));
if isempty(missing)
  disp("PASS: every measured id exists in world.dat");
else
  printf("FAIL: %d measured ids not in world.dat (numbering mismatch?), e.g. %d\n", numel(missing), missing(1));
endif
disp("");

% TEST 2: odometry frame vs world frame
disp("--- Test 2: odom frame vs gt frame ---");
off = D.meas(1).odom - D.meas(1).gt;
printf("frame 1 odom - gt = [%.4f %.4f %.4f]\n", off(1), off(2), off(3));
Talign = pose2T(D.meas(1).gt) * inv(pose2T(D.meas(1).odom));   % odom frame -> world frame
if norm(off) < 1e-6
  disp("odom and gt start in the same frame: no alignment needed");
else
  disp("odom frame differs from gt frame: odom results are shown raw AND aligned");
endif
% how much the offset changes along the trajectory (drift)
dd = zeros(1,n);
for t = 1:n
  dd(t) = norm(D.meas(t).odom(1:2) - D.meas(t).gt(1:2));
end
printf("odom-gt position difference: first %.3f m, last %.3f m, max %.3f m\n\n", dd(1), dd(end), max(dd));

for k = 1:numel(ids)
  gtp = D.world(D.world(:,1)==ids(k), 2:4)';
  e3(k) = norm(Pw(:,k) - gtp);
end
printf("median %.3f mean %.3f  90%% %.3f  max %.3f  >0.5m: %d of %d\n", median(e3), mean(e3), max(e3), sum(e3>0.5), numel(e3), sum(e3));
printf("\ndati struttura\n");
fieldnames(D.meas(1))

% TESTS 3, 4, 5: counts and several pairs, gt and odom
disp("--- Tests 3/4/5: multiple pairs ---");
printf("%-9s %-12s %6s %6s %5s %9s %9s %9s  %s\n", ...
       "pair", "poses", "shared", "tri", "miss", "median", "p90", "max", "result");

n_fail = 0;
modes = {"gt", true, eye(4); "odom raw", false, eye(4); "odom aligned", false, Talign};
for p = 1:rows(pairs)
  i = pairs(p,1); j = pairs(p,2);
  if j > n, continue; endif
  for m = 1:rows(modes)
    r = evalPair(D, i, j, modes{m,2}, min_base, modes{m,3});
    pair_s = sprintf("(%d,%d)", i, j);
    if isempty(r.e)
      printf("%-9s %-12s %6d %6d %5s %9s %9s %9s  skipped (baseline < %.2f or no points)\n", ...
             pair_s, modes{m,1}, r.n_shared, r.n_tri, "-", "-", "-", "-", min_base);
      continue;
    endif
    res = "";
    if strcmp(modes{m,1}, "gt")      % only gt has a pass/fail criterion
      ok = median(r.e) < tol_gt_med && max(r.e) < tol_gt_max ...
           && r.n_tri >= min_ratio*r.n_shared && r.n_missing == 0;
      res = ifelse_str(ok);
      if !ok, n_fail++; endif
    endif
    printf("%-9s %-12s %6d %6d %5d %9.2e %9.2e %9.2e  %s\n", ...
           pair_s, modes{m,1}, r.n_shared, r.n_tri, r.n_missing, ...
           median(r.e), prctile(r.e,90), max(r.e), res);
  endfor
endfor

printf("\nOutliers above 0.5 m (gt, pair 1,10): ");
r = evalPair(D, 1, min(10,n), true, min_base, eye(4));
if isempty(r.e), disp("n/a"); else printf("%d of %d\n", sum(r.e > 0.5), numel(r.e)); endif

if n_fail == 0
  disp("\nAll gt tests passed.");
else
  printf("\n%d gt pair(s) FAILED. If gt fails, pose/camera conventions problem\n", n_fail);
endif
