1;

% the ProjectPoint function is taken from the course material file on projective geometry

function ray = backProject(pixel, K)

    ray = K \ [pixel(1); pixel(2); 1];

    ray = ray / norm(ray);

end