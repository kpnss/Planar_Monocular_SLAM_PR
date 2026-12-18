1; 
source "load_data.m";
source "init_landmarks.m";
D = load_all("assignment/data", "trajectory.dat");
[ids, Pw, err] = triangulatePair(D, 1, 10, false);   

for k = 1:numel(ids)
  gtp = D.world(D.world(:,1)==ids(k), 2:4)';
  e3(k) = norm(Pw(:,k) - gtp);
end
printf("median %.3f mean %.3f  90%% %.3f  max %.3f  >0.5m: %d of %d\n", median(e3), mean(e3), max(e3), sum(e3>0.5), numel(e3));
printf("\ndati struttura\n");
fieldnames(D.meas(1))