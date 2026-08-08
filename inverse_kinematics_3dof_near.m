function q = inverse_kinematics_3dof_near(x, y, l1, l2, l3, q_current)
    % Υπολογισμός αντίστροφου κινηματικού με επιλογή λύσης κοντά στο q_current
    
    r = sqrt(x^2 + y^2);
    
    % Έλεγχος προσβασιμότητας
    max_reach = l1 + l2 + l3;
    min_reach = abs(l1 - l2 - l3);
    
    if r > max_reach
        r = max_reach;
    elseif r < min_reach
        r = min_reach;
    end
    
    % Υπολογισμός q1
    q1 = atan2(y, x);
    
    % Υπολογισμός q3 (και οι δύο λύσεις)
    cos_q3 = (r^2 - l1^2 - l2^2 - l3^2) / (2*l1*l2);
    cos_q3 = max(-1, min(1, cos_q3));
    
    % Λύση 1: elbow-up
    q3_1 = acos(cos_q3);
    % Λύση 2: elbow-down
    q3_2 = -acos(cos_q3);
    
    % Υπολογισμός q2 για κάθε λύση
    alpha = atan2(y - l1*sin(q1), x - l1*cos(q1));
    cos_phi = (l2^2 + r^2 - l3^2) / (2*l2*r);
    cos_phi = max(-1, min(1, cos_phi));
    phi = acos(cos_phi);
    
    q2_1 = alpha - phi - q1;
    q2_2 = alpha + phi - q1;
    
    % Δημιουργία των δύο λύσεων
    q_sol1 = [q1; q2_1; q3_1];
    q_sol2 = [q1; q2_2; q3_2];
    
    % Προσαρμογή γωνιών για να είναι κοντά στο q_current
    for i = 1:3
        % Για την πρώτη λύση
        diff1 = q_sol1(i) - q_current(i);
        while abs(diff1) > pi
            if diff1 > pi
                q_sol1(i) = q_sol1(i) - 2*pi;
            elseif diff1 < -pi
                q_sol1(i) = q_sol1(i) + 2*pi;
            end
            diff1 = q_sol1(i) - q_current(i);
        end
        
        % Για τη δεύτερη λύση
        diff2 = q_sol2(i) - q_current(i);
        while abs(diff2) > pi
            if diff2 > pi
                q_sol2(i) = q_sol2(i) - 2*pi;
            elseif diff2 < -pi
                q_sol2(i) = q_sol2(i) + 2*pi;
            end
            diff2 = q_sol2(i) - q_current(i);
        end
    end
    
    % Επιλογή της κοντινότερης λύσης
    dist1 = norm(q_sol1 - q_current);
    dist2 = norm(q_sol2 - q_current);
    
    if dist1 <= dist2
        q = q_sol1;
    else
        q = q_sol2;
    end
end