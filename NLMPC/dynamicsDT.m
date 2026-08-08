function x_next = dynamicsDT(x, u, params, Ts)
    % Κατάσταση
    X = x(1); Y = x(2); theta = x(3);
    dx = x(4); dy = x(5); dth = x(6);
    xi = [X; Y; theta];
    dxi = [dx; dy; dth];
    
    % Είσοδοι
    s1 = u(1); s2 = u(2);
    f1 = u(3); f2 = u(4);
    
    % Παράμετροι
    m = params(1); Iz = params(2);
    w = params(3); h = params(4);
    
    % Πίνακας αδράνειας αντικειμένου (από PDF)
    M0 = diag([m, m, Iz]);
    
    % Πίνακας περιστροφής
    R = [cos(theta) -sin(theta);
         sin(theta)  cos(theta)];
    
    % Σημεία επαφής στο world frame
    p = [X; Y];
    p1 = p + R * [s1; -h/2];
    p2 = p + R * [w/2; s2];
    
    % Ιακωβιανές J_o1, J_o2 (από PDF eq. 19)
    % J_o1 = [I_2x2, -skew(p1-p)]
    % Σε 2D: skew([a; b]) = [0, -a; b, 0]? Όχι, θέλουμε 2x1 για να πολλαπλασιάσει με dθ
    
    % Η σωστή μορφή: J_o1 = [I_2x2, (p1-p)_perpendicular]
    % Έτσι ώστε: J_o1 * dξ = dp - (p1-p)_perp * dθ
    
    r1 = p1 - p;  % Διάνυσμα από CM στο σημείο επαφής 1
    r2 = p2 - p;
    
    % Για 2D, η Ιακωβιανή είναι 2x3:
    % J_o1 = [1, 0, -r1_y; 0, 1, r1_x]
    J_o1 = [1, 0, -r1(2);
            0, 1, r1(1)];
    
    J_o2 = [1, 0, -r2(2);
            0, 1,  r2(1)];
    
    % Κάθετα διανύσματα επαφής στο WORLD frame
    % Από PDF eq. 7,8: n_y1_local = [0;1], n_x2_local = [-1;0]
    n1_world = R * [0; 1];    % n_y1 στο world frame
    n2_world = R * [-1; 0];   % n_x2 στο world frame
    
    % Υπολογισμός δυνάμεων σύμφωνα με την εξίσωση (3)
    % M0 * dξ/dt + fr = J_o1^T * n1 * f1 + J_o2^T * n2 * f2
    F_obj = J_o1' * (n1_world * f1) + J_o2' * (n2_world * f2);
    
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




    % Τριβή
    fr = friction(dxi,0.63, w, h, m, 0.4);
    
    % Επιτάχυνση
    ddxi = M0 \ (F_obj + fr);
    
    % Ολοκλήρωση
    x_next = x + Ts * [dxi; ddxi];
end