1;
% total_least_squares_planar.m -- doTotalLS of the course for planar motion.
% Identical to doTotalLS (total_least_squares.m) except for the lines marked PLANAR:
% besides the first pose (gauge), z, rx, ry of every pose are blocked too, i.e. their
% rows/columns are removed from the linear system (course slides, "Eliminating Variables").

function [XR, XL, chi_stats_p, num_inliers_p,chi_stats_r, num_inliers_r, H, b] = doTotalLSPlanar(XR, XL,
	     Zp, projection_associations,
	     Zr, pose_associations,
	     num_poses,
	     num_landmarks,
	     num_iterations,
	     damping,
	     kernel_threshold)

  global pose_dim;
  global landmark_dim;

  chi_stats_l=zeros(1,num_iterations);
  num_inliers_l=zeros(1,num_iterations);
  chi_stats_p=zeros(1,num_iterations);
  num_inliers_p=zeros(1,num_iterations);
  chi_stats_r=zeros(1,num_iterations);
  num_inliers_r=zeros(1,num_iterations);

  # size of the linear system
  system_size=pose_dim*num_poses+landmark_dim*num_landmarks;

  # PLANAR: variables that are solved for
  free=true(system_size,1);
  free(1:pose_dim)=false;                       # first pose blocked (as the course)
  for (pose_index=2:num_poses)
    i0=poseMatrixIndex(pose_index, num_poses, num_landmarks);
    free(i0+[2 3 4])=false;                     # PLANAR: z, rx, ry blocked (pose = [x y z rx ry rz])
  endfor

  for (iteration=1:num_iterations)
    [H_poses, b_poses, chi_, num_inliers_] = linearizePoses(XR, XL, Zr, pose_associations,num_poses, num_landmarks, kernel_threshold);
    chi_stats_r(iteration)+=chi_;
    num_inliers_r(iteration)=num_inliers_;

    H=H_poses;
    b=b_poses;
    if (num_landmarks)
      [H_projections, b_projections, chi_, num_inliers_] = linearizeProjections(XR, XL, Zp, projection_associations,num_poses, num_landmarks, kernel_threshold);
      chi_stats_p(iteration)+=chi_;
      num_inliers_p(iteration)=num_inliers_;
      H+=H_projections;
      b+=b_projections;
    endif;

    H+=eye(system_size)*damping;
    dx=zeros(system_size,1);

    dx(free)=-(H(free,free)\b(free));
    [XR, XL]=boxPlus(XR,XL,num_poses, num_landmarks, dx);
  endfor
endfunction

# implementation of the boxplus
# applies a perturbation to a set of landmarks and robot poses
# input:
#   XR: the robot poses (4x4xnum_poses: array of homogeneous matrices)
#   XL: the landmark pose (3xnum_landmarks matrix of landmarks)
#   num_poses: number of poses in XR (added for consistency)
#   num_landmarks: number of landmarks in XL (added for consistency)
#   dx: the perturbation vector of appropriate dimensions
#       the poses come first, then the landmarks
# output:
#   XR: the robot poses obtained by applying the perturbation
#   XL: the landmarks obtained by applying the perturbation

function [XR, XL]=boxPlus(XR, XL, num_poses, num_landmarks, dx)
  global pose_dim;
  global landmark_dim;
  for(pose_index=1:num_poses)
    pose_matrix_index=poseMatrixIndex(pose_index, num_poses, num_landmarks);
    dxr=dx(pose_matrix_index:pose_matrix_index+pose_dim-1);
    XR(:,:,pose_index)=v2t(dxr)*XR(:,:,pose_index);
  endfor;
  for(landmark_index=1:num_landmarks)
    landmark_matrix_index=landmarkMatrixIndex(landmark_index, num_poses, num_landmarks);
    dxl=dx(landmark_matrix_index:landmark_matrix_index+landmark_dim-1,:);
    XL(:,landmark_index)+=dxl;
  endfor;
endfunction;