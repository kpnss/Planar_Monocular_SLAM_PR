1;

function pixel = projectPoint(Pc, K)

    p = K * Pc;

    pixel = [
        p(1) / p(3);
        p(2) / p(3)
    ];

end

function ray = backProject(pixel, K)

    ray = K \ [pixel(1); pixel(2); 1];

    ray = ray / norm(ray);

end