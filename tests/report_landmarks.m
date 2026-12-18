1;
% Shared evaluation of an estimated landmark map against world.dat.
% Used by the tests of method A (triangulation) and method B (least squares),
% so both print exactly the same metrics.

% column titles, call it once before the report lines
function reportHeader()
  printf("%-14s %6s %8s %8s %8s %9s %9s %8s\n", ...
         "", "n", "median", "p90", "RMSE", "max", ">0.5m", "time[s]");
endfunction

% name: label of the line
% ids : landmark ids (0-based)       P: 3xN estimated positions (same order as ids)
% t   : optional computation time in seconds
function report(name, D, ids, P, t = NaN)
  [found, loc] = ismember(ids, D.world(:,1));       % ids missing in world.dat are ignored
  e = sqrt(sum((P(:,found) - D.world(loc(found),2:4)').^2, 1));

  t_str = "-";
  if !isnan(t)
    t_str = sprintf("%.2f", t);
  endif
  printf("%-14s %6d %8.3f %8.3f %8.3f %9.3f %9d %8s\n", ...
         name, numel(e), median(e), prctile(e,90), sqrt(mean(e.^2)), max(e), sum(e>0.5), t_str);
endfunction