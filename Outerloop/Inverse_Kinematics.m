clear; clc; close all;

%% 1. Παράμετροι
l1 = 0.5; l2 = 0.5; l3 = 0.5; 
base = [0.8; 0.2];
target = [0.2; 0];
phi_deg = 135; 
phi = deg2rad(phi_deg);

%% 2. ΑΝΤΙΣΤΡΟΦΗ ΚΙΝΗΜΑΤΙΚΗ (Inverse Kinematics)
xc = target(1) - l3 * cos(phi);
yc = target(2) - l3 * sin(phi);

dx = xc - base(1);
dy = yc - base(2);
r_sq = dx^2 + dy^2;
r = sqrt(r_sq);

% if r > (l1 + l2) || r < abs(l1 - l2)
%     error('Το σημείο είναι εκτός εμβέλειας!');
% end

% Υπολογισμός γωνιών
cos_q2 = (r_sq - l1^2 - l2^2) / (2 * l1 * l2);
q2 = acos(max(-1, min(1, cos_q2))); 
q1 = atan2(dy, dx) - atan2(l2 * sin(q2), l1 + l2 * cos(q2));
q3 = phi - q1 - q2;
q = [q1; q2; q3];

%% 3. ΕΥΘΕΙΑ ΚΙΝΗΜΑΤΙΚΗ (Forward Kinematics - ΕΠΑΛΗΘΕΥΣΗ)
% Χρησιμοποιούμε τις γωνίες q για να βρούμε πού βρίσκεται το άκρο
[x_fk, y_fk] = forward_kinematics(q, l1, l2, l3, base);

% Υπολογισμός σφάλματος
error_dist = sqrt((x_fk - target(1))^2 + (y_fk - target(2))^2);

fprintf('--- ΕΠΑΛΗΘΕΥΣΗ ---\n');
fprintf('Στόχος: (%.4f, %.4f)\n', target(1), target(2));
fprintf('Υπολογισμένη θέση (FK): (%.4f, %.4f)\n', x_fk, y_fk);
fprintf('Σφάλμα: %.2e m\n', error_dist);

%% 4. Γραφική Απεικόνιση
figure('Color', 'w', 'Name', '3-DOF Robot Analysis');
plot_robot(q, l1, l2, l3, base);
plot(target(1), target(2), 'rp', 'MarkerSize', 15, 'MarkerFaceColor', 'y');
title(['Επαλήθευση: Σφάλμα = ' num2str(error_dist)]);
legend('Βραχίονας', 'Στόχος');
grid on; axis equal;

%% ΣΥΝΑΡΤΗΣΕΙΣ
function [x, y] = forward_kinematics(q, l1, l2, l3, base)
    % Υπολογισμός θέσης άκρου με βάση τις γωνίες
    x = base(1) + l1*cos(q(1)) + l2*cos(q(1)+q(2)) + l3*cos(q(1)+q(2)+q(3));
    y = base(2) + l1*sin(q(1)) + l2*sin(q(1)+q(2)) + l3*sin(q(1)+q(2)+q(3));
end

function plot_robot(q, l1, l2, l3, base)
    % Υπολογισμός όλων των αρθρώσεων για το plot
    x = [base(1), ...
         base(1) + l1*cos(q(1)), ...
         base(1) + l1*cos(q(1)) + l2*cos(q(1)+q(2)), ...
         base(1) + l1*cos(q(1)) + l2*cos(q(1)+q(2)) + l3*cos(q(1)+q(2)+q(3))];
    y = [base(2), ...
         base(2) + l1*sin(q(1)), ...
         base(2) + l1*sin(q(1)) + l2*sin(q(1)+q(2)), ...
         base(2) + l1*sin(q(1)) + l2*sin(q(1)+q(2)) + l3*sin(q(1)+q(2)+q(3))];
    plot(x, y, '-o', 'LineWidth', 4, 'MarkerSize', 10, 'MarkerFaceColor', 'b');
    hold on;
end