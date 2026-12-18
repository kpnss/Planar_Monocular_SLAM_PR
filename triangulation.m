1;

source "assignment/tools/utilities/geometry_helpers_3d.m"   % v2t, skew
source "epipolar.m"              % triangulatePoints 

% planar odometry/gt pose [x y theta] -> 4x4 robot->world transform
function T = pose2T(p)
  T = v2t([p(1); p(2); 0; 0; 0; p(3)]);
endfunction

% Triangulates landmarks seen in both measurement i and measurement j.
% D        : struct from load_all
% i, j     : indices into D.meas
% use_gt   : true -> use gt poses, false -> use odometry (default)
% min_base : minimum baseline in meters between the two cameras
% Returns:
%   ids_ok : landmark ids that were triangulated (1xN)
%   P_w    : their positions in the world frame (3xN)
%   err    : distance between the two rays at closest approach (1xN)
function [ids_ok, P_w, err] = triangulatePair(D, i, j, use_gt=false, min_base=0.1)
  ids_ok = []; P_w = zeros(3,0); err = [];

  if use_gt
    pi_ = D.meas(i).gt;   pj_ = D.meas(j).gt;
  else
    pi_ = D.meas(i).odom; pj_ = D.meas(j).odom;
  endif

  Ti = pose2T(pi_) * D.cam.T_rc;     % cam i -> world
  Tj = pose2T(pj_) * D.cam.T_rc;     % cam j -> world
  X  = inv(Tj) * Ti;                 % cam i -> cam j

  if norm(X(1:3,4)) < min_base       % not enough baseline
    return;
  endif

  % landmarks seen in both views, with matching pixel order
  [ids, ia, ib] = intersect(D.meas(i).pts(:,2), D.meas(j).pts(:,2));
  if isempty(ids), return; endif
  pix_i = D.meas(i).pts(ia,3:4)';
  pix_j = D.meas(j).pts(ib,3:4)';

  [n, P, e, ok_idx] = triangulatePoints(D.cam.K, X, pix_i, pix_j);
  if n == 0, return; endif

  % keep points with sensible depth in cam i
  keep = (P(3,:) > D.cam.z_near) & (P(3,:) < D.cam.z_far);
  P = P(:,keep); e = e(keep); ok_idx = ok_idx(keep);

  Pj = X(1:3,:) * [P; ones(1, columns(P))];      % same points in camera j frame
  keep = (P(3,:)  > D.cam.z_near) & (P(3,:)  < D.cam.z_far) & ...
        (Pj(3,:) > D.cam.z_near) & (Pj(3,:) < D.cam.z_far);
  P = P(:,keep); e = e(keep); ok_idx = ok_idx(keep);

  P_w    = Ti(1:3,:) * [P; ones(1,size(P,2))];   % cam i frame -> world
  ids_ok = ids(ok_idx)';
  err    = e;
endfunction