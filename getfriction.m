function fr = getfriction(v)
        % Παράμετροι
        a = 0.63;
        w = 0.2; lambda = 0.4; % Διαστάσεις αντικειμένου
        R1 = sqrt(w*lambda/pi);
        mu = 0.4;
        mass = 4; g = 9.81;
        Fn = mass * g; % Η κάθετη δύναμη είναι m*g, όχι 10*10

        % Μέγιστες τιμές δύναμης και ροπής
        f_max = mu * Fn;
        tau_max = a * R1 * mu * Fn;

        % Ο σωστός πίνακας Alpha (σύμφωνα με το μοντέλο Limit Surface)
        % Χρησιμοποιούμε τα τετράγωνα για την ελλειψοειδή επιφάνεια
        Alpha_inv = diag([f_max^2, f_max^2, tau_max^2]);

        % Υπολογισμός της "νόρμας" της ταχύτητας με βάση τον πίνακα
        weighted_v_norm = sqrt(v' * Alpha_inv * v);

        epsilon = 0.000001; % Κατώφλι ευστάθειας
        %epsilon_linear = 0.000001 
        if weighted_v_norm < epsilon
            % Γραμμική περιοχή για να μην έχουμε διαίρεση με το μηδέν
            % και για να σταματάει το αντικείμενο χωρίς ταλαντώσεις
            fr = -(Alpha_inv * v) / epsilon;
            %fr = [-f_max;-f_max;-tau_max];
        else
            % Κανονική τριβή (στην επιφάνεια του ελλειψοειδούς)
            fr = -(Alpha_inv * v) / weighted_v_norm;
        end
end