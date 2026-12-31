1;

source "assignment/tools/utilities/geometry_helpers_3d.m" 

% triangulates a point, passing through two lines
% one passing through the origin, and having
% direction vector d1
% one passing through a point p2, and having
% direction d2
function [success, p, e]=triangulatePoint(p2, d1, d2)
  p=zeros(3,1);
  success=false;
  e=-1;
                      
  D=[-d1, d2];         #assemble system matrix to find ascissa 
  s=-(D'*D)\(D'*p2);          #s: ascissa of closest point on p1 and p2
  if (s(1)<0 || s(2)<0)
    return;
  endif;
  success=true;
  p1_triangulated=d1*s(1);   # point on 1st line
  p2_triangulated=d2*s(2)+p2; # point on 2nd line
  e=norm(p1_triangulated-p2_triangulated); #difference between the points
  p=0.5*(p1_triangulated+p2_triangulated);               #midpoint
endfunction;

# triangulates a batch of points in image coords,
# X: is the pose of the world w.r.t the 2nd camera
function [n_success, P, errors, ok_idx] = triangulatePoints(K,X,P1_img,P2_img)
  #initialize vars
  n_points=size(P1_img,2);
  P=zeros(3,n_points);
  errors=zeros(1,n_points);
  n_success= 0;
  ok_idx = zeros(1,n_points);
  
  #inverse transform
  iX=inv(X);
  #inverse camera matrix
  iK=inv(K);
  #inverse rotation * inverse camera matix
  iRiK=iX(1:3,1:3)*iK;

  #express the points in camera coordinates
  #rotate the direction vector of P2 in world frame
  D1_cam=iK*[P1_img; ones(1,n_points)];
  D2_cam=iRiK*[P2_img; ones(1,n_points)];
  p2=iX(1:3,4);
  for (i=1:n_points)
    p1_cam=D1_cam(:,i);
    p2_cam=D2_cam(:,i);
    [success, p, e]=triangulatePoint(p2, p1_cam, p2_cam);
    if (success==true)
      ++n_success;
      P(:,n_success)=p;
      errors(n_success)=e;
      ok_idx(n_success)=i;
    endif;
  endfor;
  P = P(:,1:n_success);
  errors = errors(1:n_success);
  ok_idx = ok_idx(1:n_success);
endfunction