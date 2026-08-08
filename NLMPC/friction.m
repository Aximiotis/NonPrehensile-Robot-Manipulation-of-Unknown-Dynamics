function fr = friction(v,a,w,lambda,mass,mu)
    R1 = sqrt(w*lambda/pi);
    g = 9.81;
    Fn = mass * g; 
    f_max = mu * Fn;
    tau_max = a * R1 * mu * Fn;
    Alpha_inv = diag([f_max^2, f_max^2, tau_max^2]);
    weighted_v_norm = sqrt(v' * Alpha_inv * v);
    epsilon = 10; % Κατώφλι ευστάθειας
    if weighted_v_norm < epsilon
         fr = -(Alpha_inv * v) / epsilon;
    else
         fr = -(Alpha_inv * v) / weighted_v_norm;
    end

end