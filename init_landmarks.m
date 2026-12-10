1;
% Landmark estimation from many triangulated frame pairs.

source "triangulation.m"   % triangulatePair

function [landmark_ids, P_init, counts] = estimateLandmarks(D, use_gt, min_base)

    n = numel(D.meas);

    all_ids = [];
    all_points = zeros(3, 0);

    % Triangulate landmarks using all frame pairs
    for i = 1:n-1
        for j = i+1:n

            [ids, P_w, err] = triangulatePair(D, i, j, use_gt, min_base);

            if isempty(ids)
                continue;
            endif

            % Keep only finite 3D estimates
            valid = all(isfinite(P_w), 1);

            all_ids = [all_ids; ids(valid)(:)];
            all_points = [all_points, P_w(:, valid)];

        endfor
    endfor

    % Merge estimates belonging to the same landmark
    landmark_ids = unique(all_ids);

    P_init = zeros(3, numel(landmark_ids));
    counts = zeros(numel(landmark_ids), 1);

    for k = 1:numel(landmark_ids)

        idx = find(all_ids == landmark_ids(k));

        P_init(:, k) = mean(all_points(:, idx), 2);
        counts(k) = numel(idx);

    endfor

endfunction


%% Filters added
function [landmark_ids, P_init, counts] = estimateLandmarksRobust(D, use_gt, min_base, min_gap, max_gap, max_ray_gap)

    n = numel(D.meas);

    all_ids = [];
    all_points = zeros(3, 0);

    for i = 1:n-min_gap
        for j = i+min_gap : min(i+max_gap, n)           % filter 1: frame gap (min_gap, max_gap)

            [ids, P_w, err] = triangulatePair(D, i, j, use_gt, min_base);

            if isempty(ids)
                continue;
            endif

            valid = all(isfinite(P_w), 1) & (err < max_ray_gap);   % filter 2: ray distance if it's too large discard

            all_ids = [all_ids; ids(valid)(:)];
            all_points = [all_points, P_w(:, valid)];

        endfor
    endfor

    % Merge estimates belonging to the same landmark (same as the base version)
    landmark_ids = unique(all_ids);

    P_init = zeros(3, numel(landmark_ids));
    counts = zeros(numel(landmark_ids), 1);

    for k = 1:numel(landmark_ids)

        idx = find(all_ids == landmark_ids(k));

        P_init(:, k) = mean(all_points(:, idx), 2);
        counts(k) = numel(idx);

    endfor

endfunction