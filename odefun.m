function dq = odefun(t,q,gamma,s1,s2,...
    m11,m12,m13,l11,l12,l13,I11,I12,I13,...
    m21,m22,m23,l21,l22,l23,I21,I22,I23,...
    pbo1,pbo2)

    %% 1. ΠΑΡΑΜΕΤΡΟΙ ΑΝΤΙΚΕΙΜΕΝΟΥ
    dx = 0.05;
    dy = 0.03;
    l = 0.4;
    w = 0.2;
    m = 4.0;
    Iz = (1/12)*m*(l^2+w^2)+m*(dx^2+dy^2);

    force_int1 = q(23);
    force_int2 = q(24);

    %% 2. ΑΠΟΣΥΝΘΕΣΗ ΚΑΤΑΣΤΑΣΕΩΝ
    x = q(1); y = q(2); theta = q(3);
    x_dot = q(4); y_dot = q(5); theta_dot = q(6);
    mdx_hat = q(7); mdy_hat = q(8); m_hat = q(9); Iz_hat = q(10);
    
    % Θέσεις και ταχύτητες βραχιόνων
    q1 = q(11:13); q2 = q(14:16);
    q1_dot = q(17:19); q2_dot = q(20:22);

    %% 3. ΤΡΙΒΗ
    v = [x_dot - theta_dot*dx*sin(theta) - theta_dot*dy*cos(theta);
         y_dot + theta_dot*dx*cos(theta) - theta_dot*dy*sin(theta);
         theta_dot];
    fr = getfriction(v);

    %% 4. ΠΙΝΑΚΕΣ ΑΝΤΙΚΕΙΜΕΝΟΥ
    M = [m, 0, (-dx*sin(theta)-dy*cos(theta))*m;
         0, m, (dx*cos(theta)-dy*sin(theta))*m;
         (-dx*sin(theta)-dy*cos(theta))*m, (dx*cos(theta)-dy*sin(theta))*m, Iz];

    C = [0, 0, (-dx*cos(theta)+dy*sin(theta))*m*theta_dot;
         0, 0, (-dx*sin(theta)-dy*cos(theta))*m*theta_dot;
         0, 0, 0];
    
    %% 5. ΕΠΙΘΥΜΗΤΗ ΤΡΟΧΙΑ
    [x_d, y_d, theta_d, x_dotd, y_dotd, theta_dotd, x_ddotd, y_ddotd, theta_ddotd] = getInstance(t);

    %% 6. ADAPTIVE SMC ΓΙΑ ΤΟ ΑΝΤΙΚΕΙΜΕΝΟ
    R1 = [-sin(theta), -cos(theta), 0;
           cos(theta), -sin(theta), 0;
           0, 0, 1];

    e = [x-x_d; y-y_d; theta-theta_d];
    e_dot = [x_dot-x_dotd; y_dot-y_dotd; theta_dot-theta_dotd];

    Lambda = 1 * [10, 0, 0; 0, 10, 0; 0, 0, 10];
    K_smc = 1 * [6, 0, 0; 0, 6, 0; 0, 0, 6];

    s = e_dot + Lambda * e;

    qr_dot = [x_ddotd; y_ddotd; theta_ddotd] - Lambda * e_dot;
    qr = [x_dotd; y_dotd; theta_dotd] - Lambda * e;

    Y = [qr_dot(1), -qr_dot(3)*sin(theta) - theta_dot*qr(3)*cos(theta), ...
         qr_dot(3)*cos(theta) + theta_dot*qr(3)*sin(theta), 0;
         qr_dot(2), qr_dot(3)*cos(theta) - theta_dot*qr(3)*sin(theta), ...
         -qr_dot(3)*sin(theta) - theta_dot*qr(3)*cos(theta), 0;
         0, -sin(theta)*qr_dot(1) + cos(theta)*qr_dot(2), ...
         -cos(theta)*qr_dot(1) - sin(theta)*qr_dot(2), qr_dot(3)];

    parameters = [m_hat; mdx_hat; mdy_hat; Iz_hat];
    parameters_dot = -gamma * Y' * s;
    u = R1' * (Y*parameters - K_smc*s - 157*sat(s, 0.1));

    %% 7. ΒΕΛΤΙΣΤΟΠΟΙΗΣΗ ΓΙΑ s1, s2
    weights = [1, 43000];
    
    s1(end+1) = 0;
    s2(end+1) = 0;
    

    for j = 1:2
        gamma_gd = 1;
        d = vector(u(1), u(2), s1(end-1), s2(end-1), weights(1), weights(2), 1, s1(end), s2(end), u(3));

        if s1(end) < -0.2
            s1(end) = -0.2;
        elseif s1(end) > 0.2
            s1(end) = 0.2;
        else
            s1(end) = s1(end) + gamma_gd * d(1);
        end

        if s2(end) < -0.1
            s2(end) = -0.1;
        elseif s2(end) > 0.1
            s2(end) = 0.1;
        else
            s2(end) = s2(end) + gamma_gd * d(2);
        end
    end

    s1 = [s1, s1(end)];
    s2 = [s2, s2(end)];

    % Η ροπή που πρέπει να ασκηθεί στο αντικείμενο
    u(3) = s1(end) * u(1) + s2(end) * u(2);

    %% 8. ΜΕΤΑΦΟΡΑ ΤΗΣ ΤΡΙΒΗΣ ΣΤΟ ΓΕΩΜΕΤΡΙΚΟ ΚΕΝΤΡΟ
    fr_1 = [fr(1); fr(2); 
            fr(3) - (dx*sin(theta) + dy*cos(theta))*fr(1) + (dx*cos(theta) - dy*sin(theta))*fr(2)];

    %% 9. ΠΑΡΑΓΩΓΟΙ ΠΑΡΑΜΕΤΡΩΝ (ΜΕ ΠΡΟΒΟΛΗ)
    phi_m = parameters_dot(1);
    phi_mdx = parameters_dot(2);
    phi_mdy = parameters_dot(3);
    phi_Iz = parameters_dot(4);

    m_min = 2; m_max = 10;
    b_min = -2.5; b_max = 2.5;
    d_min = -2.5; d_max = 2.5;
    L_min = 0.12; L_max = 10;

    dq = zeros(22, 1);
    dq(1) = q(4);
    dq(2) = q(5);
    dq(3) = q(6);

    if (m_hat >= m_max && phi_m > 0)
        dq(9) = 0;
    elseif (m_hat <= m_min && phi_m < 0)
        dq(9) = 0;
    else
        dq(9) = phi_m;
    end

    if (mdx_hat >= b_max && phi_mdx > 0)
        dq(7) = 0;
    elseif (mdx_hat <= b_min && phi_mdx < 0)
        dq(7) = 0;
    else
        dq(7) = phi_mdx;
    end

    if (mdy_hat >= d_max && phi_mdy > 0)
        dq(8) = 0;
    elseif (mdy_hat <= d_min && phi_mdy < 0)
        dq(8) = 0;
    else
        dq(8) = phi_mdy;
    end

    if (Iz_hat >= L_max && phi_Iz > 0)
        dq(10) = 0;
    elseif (Iz_hat <= L_min && phi_Iz < 0)
        dq(10) = 0;
    else
        dq(10) = phi_Iz;
    end

    %% 10. ΠΙΝΑΚΕΣ ΡΟΜΠΟΤ
    M1 = computeM(q(11:13), m11, m12, m13, l11, l12, l13, I11, I12, I13);
    M2 = computeM(q(14:16), m21, m22, m23, l21, l22, l23, I21, I22, I23);
    C1 = computeCoriolis(q(11:13), q(17:19), m11, m12, m13, l11, l12, l13);
    C2 = computeCoriolis(q(14:16), q(20:22), m21, m22, m23, l21, l22, l23);

    J1 = Jacobian(q(11:13), l11, l12, l13);
    J2 = Jacobian(q(14:16), l21, l22, l23);
    J1_dot = Jacobian_dot(q(11:13), q(17:19), l11, l12, l13);
    J2_dot = Jacobian_dot(q(14:16), q(20:22), l21, l22, l23);

    %% 11. ΥΠΟΛΟΓΙΣΜΟΣ ΘΕΣΕΩΝ END-EFFECTOR
    function p = position(q, l1, l2, l3)
        x1 = l1*cos(q(1)) + l2*cos(q(1)+q(2)) + l3*cos(q(1)+q(2)+q(3));
        y1 = l1*sin(q(1)) + l2*sin(q(1)+q(2)) + l3*sin(q(1)+q(2)+q(3));
        p = [x1; y1; 0];
    end

    R_theta = [cos(theta), -sin(theta); sin(theta), cos(theta)];

    pe1 = position(q(11:13), l11, l12, l13);
    pe2 = position(q(14:16), l21, l22, l23);
    
    p_1 = (pe1(1:2) + pbo1(1:2));
    p_2 = (pe2(1:2) + pbo2(1:2));


    %% 12. ΥΠΟΛΟΓΙΣΜΟΣ ΕΠΙΘΥΜΗΤΩΝ ΘΕΣΕΩΝ END-EFFECTOR
    p = [x; y];
    R_des = [cos(theta_d), -sin(theta_d); sin(theta_d), cos(theta_d)];
    R_des_dot = theta_dotd * [-sin(theta_d), -cos(theta_d); cos(theta_d), -sin(theta_d)];
    R_des_ddot = theta_ddotd * [-sin(theta_d), -cos(theta_d); cos(theta_d), -sin(theta_d)] + ...
                 (theta_dotd^2) * [-cos(theta_d), sin(theta_d); -sin(theta_d), -cos(theta_d)];

    s1_new = s1(end);
    s2_new = s2(end);


    % ========== ΣΗΜΑΝΤΙΚΗ ΔΙΟΡΘΩΣΗ ==========
    % Οι επιθυμητές θέσεις των end-effectors υπολογίζονται από τα s1, s2
    % και την επιθυμητή θέση του αντικειμένου
    contact1_local = [s1_new; -w/2];
    contact2_local = [l/2; s2_new];
    
    % Επιθυμητές θέσεις end-effectors
    p1d = [x_d; y_d] + R_des * contact1_local;
    p2d = [x_d; y_d] + R_des * contact2_local;
    
    % Επιθυμητές ταχύτητες (με s1_dot, s2_dot)
    p1d_dot = [x_dotd; y_dotd] + R_des_dot * contact1_local;
    p2d_dot = [x_dotd; y_dotd] + R_des_dot * contact2_local;
    
    % Επιθυμητές επιταχύνσεις (με s1_ddot, s2_ddot)
    p1d_ddot = [x_ddotd; y_ddotd] + R_des_ddot * contact1_local;
    p2d_ddot = [x_ddotd; y_ddotd] + R_des_ddot * contact2_local;

    %% 13. ΨΕΥΔΟΑΝΤΙΣΤΡΟΦΟΣ ΚΑΙ ΑΝΤΙΣΤΡΟΦΟΣ ΚΙΝΗΜΑΤΙΚΟΣ
    
    % ========== ΒΕΛΤΙΩΜΕΝΟΙ ΨΕΥΔΟΑΝΤΙΣΤΡΟΦΟΙ ==========
    % Δυναμική προσαρμογή του συντελεστή απόσβεσης


    % Αν το σφάλμα είναι μεγάλο, μειώνουμε την απόσβεση για ταχύτερη σύγκλιση
    % Αν το σφάλμα είναι μικρό, αυξάνουμε την απόσβεση για σταθερότητα  
    lambda1 = 0.1 ;
    lambda2 = 0.001 ;

    pseudoJ1 = (J1'*J1 + lambda1*eye(3)) \ J1';
    pseudoJ2 = (J2'*J2 + lambda2*eye(3)) \ J2';
 

    M_ee1 = 1 * eye(2);
    D_ee1 = 4 * eye(2);
    K_ee1 = 4 * eye(2);
    
    M_ee2 = 1 * eye(2);
    D_ee2 = 4 * eye(2);
    K_ee2 = 4 * eye(2);


    dp1 = J1 * q1_dot;
    dp2 = J2 * q2_dot;

    e1_pos = p_1 - p1d;
    e1_vel = dp1 - p1d_dot;
    e2_pos = p_2 - p2d;
    e2_vel = dp2 - p2d_dot;
    
    % Νόμος Impedance για το άκρο 1
    ddp1_desired = p1d_ddot + M_ee1 \ (-D_ee1*e1_vel - K_ee1*e1_pos);
    
    % Νόμος Impedance για το άκρο 2
    ddp2_desired = p2d_ddot + M_ee2 \ (-D_ee2*e2_vel - K_ee2*e2_pos);

 

    q1d_dot = pseudoJ1 * p1d_dot;
    q2d_dot = pseudoJ2 * p2d_dot;
    q1d_ddot = pseudoJ1 * (ddp1_desired - J1_dot*q1_dot);
    q2d_ddot = pseudoJ2 * (ddp2_desired - J2_dot*q2_dot);

    %q1d = inverse_kinematics_3dof_near(p1d(1), p1d(2), l11, l12, l13, q(11:13));
    %q2d = inverse_kinematics_3dof_near(p2d(1), p2d(2), l21, l22, l23, q(14:16));
    
    q1d = q(11:13)+0.0006*q1d_dot;
    q2d = q(14:16)+0.0006*q2d_dot;    
    
    %% 14. ΚΑΝΟΝΙΚΕΣ ΔΙΑΝΥΣΜΑΤΑ ΕΠΑΦΗΣ
    R = [cos(theta), -sin(theta); sin(theta), cos(theta)];
    n1 = R * [0; 1];
    n2 = R * [-1; 0];
    
    thdot = q(6);
    n1_dot = -thdot * [n1(2); -n1(1)];
    n2_dot = -thdot * [n2(2); -n2(1)];

    %% 15. ΠΙΝΑΚΕΣ JO
    d01 = p_1 - p;
    d02 = p_2 - p;
    d01_dot = J1*q1_dot - [x_dot; y_dot];
    d02_dot = J2*q2_dot - [x_dot; y_dot];

    d01_hat = [d01(2); -d01(1)];
    d02_hat = [d02(2); -d02(1)];
    d01dot_hat = [d01_dot(2); -d01_dot(1)];
    d02dot_hat = [d02_dot(2); -d02_dot(1)];

    Jo1 = [eye(2), -d01_hat];
    Jo2 = [eye(2), -d02_hat];
    Jo1_dot = [zeros(2,2), -d01dot_hat];
    Jo2_dot = [zeros(2,2), -d02dot_hat];

    nJu1_dot = n1_dot'*J1 + n1'*J1_dot;
    nJu2_dot = n2_dot'*J2 + n2'*J2_dot;
    nJo1_dot = n1_dot'*Jo1 + n1'*Jo1_dot;
    nJo2_dot = n2_dot'*Jo2 + n2'*Jo2_dot;

    psi1 = n1' * (p_1 - p) + w/2;
    psi2 = n2' * (p_2 - p) + l/2;
    

    % Υπολογισμός ψ1_dot και ψ2_dot (παράγωγοι των περιορισμών)
    psi1_dot = n1' * (J1*q1_dot - [x_dot; y_dot]) + n1_dot' * (p_1 - p);
    psi2_dot = n2' * (J2*q2_dot - [x_dot; y_dot]) + n2_dot' * (p_2 - p);
    
    alpha = 1;
    beta = 1;

    % Όρος Baumgarte: 2*alpha*psi_dot + beta^2*psi
    baumgarte1 = 2*alpha*psi1_dot + beta^2*psi1;
    baumgarte2 = 2*alpha*psi2_dot + beta^2*psi2;


    %% 16. ΥΒΡΙΔΙΚΟΣ ΕΛΕΓΧΟΣ ΘΕΣΗΣ-ΔΥΝΑΜΗΣ
    % Σφάλματα θέσης
    e1 = q1d - q1;
    e2 = q2d - q2;
    e1_dot = q1d_dot - q1_dot;
    e2_dot = q2d_dot - q2_dot;

    % Κέρδη
    Kp1 = 20*eye(3);
    Kv1 = 20*eye(3);
    Kv2 = 10*eye(3);
    Kp2 = 20*eye(3);


    % Ροπές ελέγχου (Computed Torque + Force Compensation)
    u1 = 1*(M1)*(q1d_ddot) + C1*q1_dot + 1*(n1'*J1)' * u(1);
    u2 = 1*(M2)*(q2d_ddot) + C2*q2_dot + 1*(n2'*J2)' * u(2);

    %% 17. ΠΡΟΣΘΗΚΗ ΟΛΟΚΛΗΡΩΤΙΚΟΥ ΕΛΕΓΧΟΥ ΔΥΝΑΜΗΣ
    % Οι ολοκληρωτές force_int1, force_int2 έρχονται από έξω
    u1_with_int = u1 + (n1'*J1)' * force_int1;
    u2_with_int = u2 + (n2'*J2)' * force_int2;

    %% 18. ΕΠΙΛΥΣΗ ΣΥΣΤΗΜΑΤΟΣ A*x = b
    A_sys = [
        M1, zeros(3,3), zeros(3,3), J1'*n1, zeros(3,1);
        zeros(3,3), M2, zeros(3,3), zeros(3,1), J2'*n2;
        zeros(3,3), zeros(3,3), M, -Jo1'*n1, -Jo2'*n2;
        n1'*J1, zeros(1,3), -n1'*Jo1, 0, 0;
        zeros(1,3), n2'*J2, -n2'*Jo2, 0, 0;
    ];

    b_sys = [u1_with_int - C1*q1_dot; 
             u2_with_int - C2*q2_dot; 
             fr_1 - C*[q(4); q(5); q(6)]; 
             nJo1_dot*[q(4); q(5); q(6)] - nJu1_dot*q1_dot-baumgarte1; 
             nJo2_dot*[q(4); q(5); q(6)] - nJu2_dot*q2_dot-baumgarte2];
    
    sol = A_sys \ b_sys;

    %% 19. ΕΞΑΓΩΓΗ ΔΥΝΑΜΕΩΝ ΕΠΑΦΗΣ

    force_contact1 = sol(10);
    force_contact2 = sol(11);
 
    %% 20. ΣΩΣΤΗ (ΣΥΝΕΧΗΣ) ΔΥΝΑΜΙΚΗ ΓΙΑ ΤΟΝ ΟΛΟΚΛΗΡΩΤΗ ΔΥΝΑΜΗΣ
    force_error1 = u(1) - force_contact1;
    force_error2 = u(2) - force_contact2;
 
    Ki_force = 10;
    force_int1_max = 10000;
    force_int2_max = 10000;
 
    % Anti-windup μέσω projection (ίδιο ύφος με τους adaptive params)
    if (force_int1 >= force_int1_max && force_error1 > 0)
        dq(23) = 0;
    elseif (force_int1 <= -force_int1_max && force_error1 < 0)
        dq(23) = 0;
    else
        dq(23) = Ki_force * force_error1;
    end
 
    if (force_int2 >= force_int2_max && force_error2 > 0)
        dq(24) = 0;
    elseif (force_int2 <= -force_int2_max && force_error2 < 0)
        dq(24) = 0;
    else
        dq(24) = Ki_force * force_error2;
    end



    %% 21. ΕΞΟΔΟΙ
    dq(4:6) = sol(7:9);
    dq(11:13) = q1_dot;
    dq(14:16) = q2_dot;
    dq(17:19) = sol(1:3);
    dq(20:22) = sol(4:6);
    
    dq = dq;

    % if (sol(10)<0 || sol(11)<0)
    %     disp(t);
    %     error("negative force");
    % end
    %disp(s1(end));
    %disp(s2(end));
    % if (norm(p_1-p1d))>0.01
    %     disp(norm(p_1-p1d));
    %     disp(t);
    % end

    disp(t);

end