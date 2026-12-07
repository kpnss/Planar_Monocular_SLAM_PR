1;

function cam = load_camera(filepath)
  fid = fopen(filepath, 'r');

  if fid == -1
    error('Cannot open camera file: %s', filepath);
  endif
  cam = struct();
  while true
    c_line = fgetl(fid);
    if ~ischar(c_line), break; end          % end of file
    elements = strsplit(strtrim(c_line));   % split on whitespace
    switch(elements{1})
      case 'camera'                          % "camera matrix:"
        cam.K = zeros(3,3);
        for r = 1:3
          cam.K(r,:) = str2double(strsplit(strtrim(fgetl(fid))));
        end
      case 'cam_transform:'
        cam.T_rc = zeros(4,4);
        for r = 1:4
          cam.T_rc(r,:) = str2double(strsplit(strtrim(fgetl(fid))));
        end
      case 'z_near:'
        cam.z_near = str2double(elements{2});
      case 'z_far:'
        cam.z_far = str2double(elements{2});
      case 'width:'
        cam.width = str2double(elements{2});
      case 'height:'
        cam.height = str2double(elements{2});
    end
  end
  fclose(fid);
end

function m = load_meas(filepath)
  fid = fopen(filepath, 'r');
  if fid == -1
    error('Cannot open measurement file: %s', filepath);
  end
  m.seq  = -1;
  m.gt   = [];
  m.odom = [];
  m.pts  = [];                       % rows: [cur_id actual_id col row]
  while true
    c_line = fgetl(fid);
    if ~ischar(c_line), break; end
    elements = strsplit(strtrim(c_line));
    switch(elements{1})
      case 'seq:'
        m.seq = str2double(elements{2});
      case 'gt_pose:'
        m.gt = str2double(elements(2:4));
      case 'odom_pose:'
        m.odom = str2double(elements(2:4));
      case 'point'
        m.pts(end+1,:) = str2double(elements(2:5));
    end
  end
  fclose(fid);

  if isempty(m.seq) || numel(m.gt) ~= 3 || numel(m.odom) ~= 3
    error('Incomplete measurement file: %s', filepath);
  endif

end

function D = load_all(folder, traj_name)
  if nargin < 2, traj_name = 'trajectory.dat'; end
  D.cam   = load_camera([folder '/camera.dat']);
  D.world = load([folder '/world.dat']);      % id x y z      (evaluation)
  D.traj  = load([folder '/' traj_name]);     % id odom(3) gt(3)
  d = dir([folder '/meas-*.dat']);
  files = sort({d.name});
  for k = 1:numel(files)
    D.meas(k) = load_meas([folder '/' files{k}]);
  end
end

% per-landmark view: LM.obs{id+1} = rows [t_index col row]  (ids start at 0)
function LM = group_by_landmark(D)
  maxid = 0;
  for t = 1:numel(D.meas)
    maxid = max([maxid; D.meas(t).pts(:,2)]);
  end
  LM.obs = cell(1, maxid+1);
  for t = 1:numel(D.meas)
    P = D.meas(t).pts;
    for j = 1:size(P,1)
      k = P(j,2) + 1;
      LM.obs{k}(end+1,:) = [D.meas(t).seq P(j,3) P(j,4)];
    end
  end
  LM.count = cellfun(@(c) size(c,1), LM.obs);
end