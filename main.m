clear;clc;

l11=0.5; l12=0.5; l13=0.5;
m11=2; m12=2; m13=2;
I11=0.044; I12=0.044; I13=0.044;
l21=0.5; l22=0.5; l23=0.5;
m21=2; m22=2; m23=2;
I21=0.044; I22=0.044; I23=0.044;
rb1= eye(3);
rb2= eye(3);
pb1 = [-0.6; -0.1; 0];
pb2 = [0.6; 0.1; 0];
pbo2 = [0.8; 0.2; 0];
pbo1 =  [-0.3; -0.4; 0];


q_robot2 = [   -2.9095;
    1.8397;
    3.4260];

q_robot1 = [-0.708060;
             1.516918;
             1.777830];

qdot1_0 = [0 , 0 , 0];
qdot2_0 = [0 , 0 , 0];

p_0 = [0,0];
pdot_0 = [0,0];
thdot_0 = 0;
% q_0 = [q1_0 , qdot1_0 , q2_0 , qdot2_0 , th0 ,p_0 ,pdot_0 ,thdot_0 ];

l = 0.4;
w = 0.2;
dx = 0.05;
dy = 0.03;
m = 4;
Iz = (1/12)*m*(l^2+w^2)+m*(dx^2+dy^2);


x = 0.0067; y = 0; theta = 0;
x_dot = 0; y_dot = 0; theta_dot = 0;


q_0 = [x;y;theta;x_dot;y_dot;theta_dot;0;0;5;0.083;-0.708060;1.516918;1.777830;-2.9095;1.8397;3.4260;0;0;0;0;0;0;0;0];


gamma = 1*eye(4);

s1 = [0];
s2 = [0];

tf = 10;


% Αρχικοποίηση ολοκληρωτών δύναμης
force_integral1 = 0;
force_integral2 = 0;

% Αποθήκευση σε global μεταβλητές για πρόσβαση από την odefun

options = odeset('MaxStep',0.001);
% Τροποποίηση της κλήσης του ode15s
[t,q] = ode15s(@(t,q) odefun(t,q,gamma,s1,s2,...
    m11,m12,m13,l11,l12,l13,I11,I12,I13,...
    m21,m22,m23,l21,l22,l23,I21,I22,I23,...
    pbo1,pbo2), [0:0.001:tf], q_0,options);

dt = 0.001;    % Βήμα χρόνου (s)
t = 0:dt:tf;   % Διάνυσμα χρόνου
N = length(t);


% % 2. Δημιουργία της Εφικτής Τροχιάς (Trajectory Generation)
% 
% 
% x_start = 0;
% y_start = 0;
% 
% x_end = -0.4;      % Τελική θέση X (αρνητική, πιο αριστερά)
% y_end = 0.2;       % Τελική θέση Y (θετική, πιο πάνω)
% 
% %  ΠΟΛΥΩΝΥΜΟ 3ου ΒΑΘΜΟΥ ΓΙΑ ΟΜΑΛΗ ΤΡΟΧΙΑ (Cubic Polynomial)
% %  ========================================================================
% 
% % Γενική μορφή: x(t) = a0 + a1*t + a2*t^2 + a3*t^3
% % Συνθήκες: x(0)=x_start, x(tf)=x_end, x_dot(0)=0, x_dot(tf)=0
% 
% % Συντελεστές για το X
% a0_x = x_start;
% a1_x = 0;
% a2_x = 0;
% a3_x = 10*(x_end - x_start) / tf^3;
% a4_x = -15*(x_end - x_start) / tf^4;
% a5_x = 6*(x_end - x_start) / tf^5;
% 
% % Συντελεστές για το Y
% a0_y = y_start;
% a1_y = 0;
% a2_y = 0;
% a3_y = 10*(y_end - y_start) / tf^3;
% a4_y = -15*(y_end - y_start) / tf^4;
% a5_y = 6*(y_end - y_start) / tf^5;
% 
% % Υπολογισμός τροχιάς (θέση, ταχύτητα, επιτάχυνση)
% x_d      = a0_x + a1_x*t + a2_x*t.^2 + a3_x*t.^3 + a4_x*t.^4 + a5_x*t.^5;
% x_dot_d  = a1_x + 2*a2_x*t + 3*a3_x*t.^2 + 4*a4_x*t.^3 + 5*a5_x*t.^4;
% x_ddot_d = 2*a2_x + 6*a3_x*t + 12*a4_x*t.^2 + 20*a5_x*t.^3;
% 
% y_d      = a0_y + a1_y*t + a2_y*t.^2 + a3_y*t.^3 + a4_y*t.^4 + a5_y*t.^5;
% y_dot_d  = a1_y + 2*a2_y*t + 3*a3_y*t.^2 + 4*a4_y*t.^3 + 5*a5_y*t.^4;
% y_ddot_d = 2*a2_y + 6*a3_y*t + 12*a4_y*t.^2 + 20*a5_y*t.^3;             % Γραμμική επιτάχυνση
% 
% 
% theta_start = 0;
% theta_end = pi/6;
% 
% s_poly = 10*(t/tf).^3 - 15*(t/tf).^4 + 6*(t/tf).^5;
% ds_poly = (30*(t/tf).^2 - 60*(t/tf).^3 + 30*(t/tf).^4)/tf;
% dds_poly = (60*(t/tf) - 180*(t/tf).^2 + 120*(t/tf).^3)/(tf^2);
% 
% theta_d = theta_start + (theta_end - theta_start)*s_poly;
% theta_dot_d = (theta_end - theta_start)*ds_poly;
% theta_ddot_d = (theta_end - theta_start)*dds_poly;



R = 0.7;
omega = pi/30 ;


x_d = R*cos(omega*t)-0.7;
y_d = R*sin(omega*t);

x_dot_d = -R*omega*sin(omega*t);
y_dot_d = R*omega*cos(omega*t);

x_ddot_d = -R*omega^2*cos(omega*t);
y_ddot_d = -R*(omega^2)*sin(omega*t);





theta_start = 0;          % αρχική γωνία (rad)
theta_end   = pi/6;       % τελική γωνία (rad)
T           = 10;        % συνολικός χρόνος (sec)

%% Συντελεστές πολυωνύμου 5ου βαθμού
a0 = theta_start;
a1 = 0;
a2 = 0;
a3 = 10*(theta_end - theta_start) / T^3;
a4 = -15*(theta_end - theta_start) / T^4;
a5 = 6*(theta_end - theta_start) / T^5;

%% Δημιουργία χρονικού διανύσματος
dt = 0.001;               % βήμα χρόνου
t  = 0:dt:T;

%% Υπολογισμός τροχιάς και παραγώγων
theta_d     = a0 + a1*t + a2*t.^2 + a3*t.^3 + a4*t.^4 + a5*t.^5;
theta_dot_d = a1 + 2*a2*t + 3*a3*t.^2 + 4*a4*t.^3 + 5*a5*t.^4;
theta_ddot_d = 2*a2 + 6*a3*t + 12*a4*t.^2 + 20*a5*t.^3;





figure();
plot(t,q(:,1),LineWidth=1.5);
hold on;
plot(t,x_d,LineWidth=1.5,Color="gr",LineStyle="--");
title("X-axis position tracking");
legend(["$x$","$x_{d}(t)$"],Interpreter="latex",FontSize=12);
grid on;


figure();
plot(t,q(:,2),LineWidth=1.5);
hold on;
plot(t,y_d,LineWidth=1.5,Color="gr",LineStyle="--");
title("Y-axis position tracking");
legend(["$y$","$y_{d}(t)$"],Interpreter="latex",FontSize=12);
grid on;


figure();
plot(t,q(:,3),LineWidth=1.5);
hold on;
plot(t,theta_d,LineWidth=1.5,Color="gr",LineStyle="--");
title("Orientation tracking");
legend(["$\theta$","$\theta_{d}(t)$"],Interpreter="latex",FontSize=12);
grid on;

figure();
plot(t,q(:,4),LineWidth=1.5);
hold on;
plot(t,x_dot_d,LineWidth=1.5,Color="gr",LineStyle="--");
title("X-axis velocity tracking");
legend(["$\dot{x}(t)$","$\dot{x}_d(t)$"],Interpreter="latex",FontSize=12);
grid on;

figure();
plot(t,q(:,5),LineWidth=1.5);
hold on;
plot(t,y_dot_d,LineWidth=1.5,Color="gr",LineStyle="--");
title("Y-axis velocity tracking");
legend(["$\dot{y}(t)$","$\dot{y}_d(t)$"],Interpreter="latex",FontSize=12);
grid on;

figure();
plot(t,q(:,6),LineWidth=1.5);
hold on;
plot(t,theta_dot_d,LineWidth=1.5,Color="gr",LineStyle="--");
title("Orientation tracking");
legend(["$\dot{\theta}(t)$","$\dot{\theta}_d(t)$"],Interpreter="latex",FontSize=12);
grid on;


% 1. Ορισμός "ψαγμένων" χρωμάτων (RGB normalized)
blue_dark   = [0.00, 0.45, 0.74];  % Κομψό μπλε για την τροχιά
green_dash  = [0.47, 0.67, 0.19];  % Απαλό πράσινο για την επιθυμητή
red_fill    = [0.85, 0.33, 0.10];  % Κεραμιδί/πορτοκαλί για το σώμα
grid_color  = [0.85, 0.85, 0.85];  % Διακριτικό γκρι για το πλέγμα

figure('Color', [1 1 1]); % Λευκό background στο παράθυρο

% 2. Σχεδίαση βασικών γραμμών τροχιάς
h1 = plot(q(:,1), q(:,2), 'Color', blue_dark, 'LineWidth', 2);
hold on;
h2 = plot(x_d, y_d, '--', 'Color', green_dash, 'LineWidth', 1.5);

% Ρυθμίσεις Άξονα
axis equal;
grid on;
ax = gca;
ax.GridColor = grid_color;
ax.GridAlpha = 0.6; 
ax.FontSize = 11;   

% 3. Ορισμός ορθογωνίου (Body frame)
l = 0.4;
w = 0.2;
corners = [ l/2  w/2;
            l/2 -w/2;
           -l/2 -w/2;
           -l/2  w/2]'; 

% --- Ορισμός Μετατοπισμένου Κέντρου Μάζας στο Body Frame ---
com_local_x = 0.05;   % Μετατόπιση κατά τον διαμήκη άξονα του σώματος
com_local_y = 0.03;  % Μετατόπιση κατά τον εγκάρσιο άξονα του σώματος
com_local = [com_local_x; com_local_y];

step = 499; 

for i = 1:step:length(q)
    x = q(i,1);
    y = q(i,2);
    theta = q(i,3);

    R = [cos(theta) -sin(theta);
         sin(theta)  cos(theta)];

    body = R * corners;
    body_x = x + body(1,:);
    body_y = y + body(2,:);

    com_global = R * com_local;
    com_x = x + com_global(1);
    com_y = y + com_global(2);

    arrow_len = l * 0.6; 
    u = arrow_len * cos(theta);
    v = arrow_len * sin(theta);

    if i == 1
        h3 = patch(body_x, body_y, red_fill, 'FaceAlpha', 0.4, 'EdgeColor', red_fill, 'LineWidth', 1.5);
        quiver(x, y, u, v, 0, 'Color', [0.2 0.2 0.2], 'LineWidth', 1.5, 'MaxHeadSize', 0.8);
        h4 = plot(com_x, com_y, 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 6); % Μαύρη τελεία για το CoM
    else
        patch(body_x, body_y, red_fill, 'FaceAlpha', 0.4, 'EdgeColor', red_fill, 'LineWidth', 1.5);
        quiver(x, y, u, v, 0, 'Color', [0.2 0.2 0.2], 'LineWidth', 1.5, 'MaxHeadSize', 0.8);
        plot(com_x, com_y, 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 6);
    end
end

% 5. Τίτλοι και Labels
title('Trajectory + Rigid Body Shape', 'FontSize', 14, 'FontWeight', 'bold', 'Color', [0.1 0.1 0.1]);
xlabel('X', 'FontSize', 12);
ylabel('Y', 'FontSize', 12);

% 6. Legend (Προσθέσαμε και το Shifted CoM)
legend([h1, h2, h3, h4], {'Actual Trajectory', 'Desired Trajectory', 'Rigid Body', 'Shifted CoM'}, ...
       'Location', 'best', 'FontSize', 10, 'EdgeColor', [0.8 0.8 0.8]);

hold off;







% Αρχικοποίηση πινάκων αποθήκευσης
u = zeros(length(t), 3);
fr = zeros(length(t), 3);
s1 = zeros(length(t), 1);
s2 = zeros(length(t), 1);
force_contact = zeros(length(t), 2);
force_error = zeros(length(t), 2);
F_desired = zeros(length(t), 2);
parameters_dot = zeros(length(t), 4);

gamma = 1*eye(4);
s1_prev = 0;
s2_prev = 0;

% Υπολογισμός για κάθε χρονική στιγμή
for i = 1:length(t)
    [u(i,:), fr(i,:), s1(i), s2(i), force_contact(i,:), force_error(i,:), F_desired(i,:), parameters_dot(i,:)] = ...
        getcontrolinput(t(i), q(i,:)', gamma, s1_prev, s2_prev, ...
        m11,m12,m13,l11,l12,l13,I11,I12,I13,...
        m21,m22,m23,l21,l22,l23,I21,I22,I23,...
        pbo1,pbo2);
    
    s1_prev = s1(i);
    s2_prev = s2(i);
end

% Σχεδίαση αποτελεσμάτων
figure();
subplot(2,2,1);
plot(t, force_contact(:,1), 'b-', 'LineWidth', 1.5);
hold on;
plot(t, F_desired(:,1), 'r--', 'LineWidth', 1.5);
title('Force 1');
legend('Contact', 'Desired');
grid on;

subplot(2,2,2);
plot(t, force_contact(:,2), 'b-', 'LineWidth', 1.5);
hold on;
plot(t, F_desired(:,2), 'r--', 'LineWidth', 1.5);
title('Force 2');
legend('Contact', 'Desired');
grid on;

subplot(2,2,3);
plot(t, force_error(:,1), 'b-', 'LineWidth', 1.5);
title('Force Error 1');
grid on;

subplot(2,2,4);
plot(t, force_error(:,2), 'b-', 'LineWidth', 1.5);
title('Force Error 2');
grid on;

% Σχεδίαση s1, s2
figure();
subplot(2,1,1);
plot(t, s1, 'b-', 'LineWidth', 1.5);
title('s1');
grid on;

subplot(2,1,2);
plot(t, s2, 'r-', 'LineWidth', 1.5);
title('s2');
grid on;












% ΠΡΟΣΘΗΚΗ ΣΤΟ ΤΕΛΟΣ ΤΟΥ ΚΩΔΙΚΑ ΣΑΣ
% ============================================

% Εξαγωγή των γωνιών των αρθρώσεων από το q
q1_joints = q(:,11:13);  % Γωνίες αρθρώσεων robot 1 (3 γωνίες)
q2_joints = q(:,14:16);  % Γωνίες αρθρώσεων robot 2 (3 γωνίες)

% Θέσεις και προσανατολισμός του σώματος
x_body = q(:,1);
y_body = q(:,2);
theta_body = q(:,3);

% Παράμετροι ρομπότ
l11=0.5; l12=0.5; l13=0.5;
l21=0.5; l22=0.5; l23=0.5;

% ΟΙ ΒΑΣΕΙΣ ΤΩΝ ΡΟΜΠΟΤ (ΣΤΑΘΕΡΕΣ ΣΤΟ ΧΩΡΟ)
base1 = [-0.3; -0.4];  % Βάση robot 1 (pbo1)
base2 = [0.8; 0.2];   % Βάση robot 2 (pbo2)

% Σημεία επαφής στο σώμα (τοπικό σύστημα του σώματος)
% ΑΥΤΑ ΕΙΝΑΙ ΤΑ pbo1 ΚΑΙ pbo2 ΣΤΟ ΤΟΠΙΚΟ ΣΥΣΤΗΜΑ ΤΟΥ ΣΩΜΑΤΟΣ
contact_on_body1 = [-0.3; -0.4];  % Σημείο επαφής robot 1 στο σώμα
contact_on_body2 = [0.4; -0.5];   % Σημείο επαφής robot 2 στο σώμα

% ============================================
% 1. ΑΝΙΜΑΤΙΟΝ ΜΕ ΤΑ ΡΟΜΠΟΤ ΚΑΙ ΤΟ ΣΩΜΑ - ΞΕΧΩΡΙΣΤΑ
% ============================================
figure('Position', [100, 100, 1400, 700]);

step_size = 200;

for i = 1:step_size:length(t)
    clf;

    % ----- Robot 1 -----
    subplot(1,2,1);
    hold on;

    % Σχεδίαση ρομπότ 1 (βάση στο base1)
    draw_robot_with_base(base1(1), base1(2), q1_joints(i,:), l11, l12, l13, 'b', '');

    % Σχεδίαση σημείου επαφής στο τέλος του ρομπότ
    [end_effector1_x, end_effector1_y] = get_end_effector(base1(1), base1(2), q1_joints(i,:), l11, l12, l13);
    plot(end_effector1_x, end_effector1_y, 'bo', 'MarkerSize', 10, 'MarkerFaceColor', 'b', 'LineWidth', 2);

    % Σχεδίαση του σώματος
    draw_body(x_body(i), y_body(i), theta_body(i), l, w, [0.8, 0.3, 0.1]);

    % Σχεδίαση σημείων επαφής στο σώμα (παγκόσμιες συντεταγμένες)
    R_body = [cos(theta_body(i)), -sin(theta_body(i));
              sin(theta_body(i)), cos(theta_body(i))];

    contact1_global = R_body * contact_on_body1 + [x_body(i); y_body(i)];
    contact2_global = R_body * contact_on_body2 + [x_body(i); y_body(i)];

    plot(contact1_global(1), contact1_global(2), 'mo', 'MarkerSize', 12, 'MarkerFaceColor', 'm', 'LineWidth', 2);
    plot(contact2_global(1), contact2_global(2), 'co', 'MarkerSize', 12, 'MarkerFaceColor', 'c', 'LineWidth', 2);

    % Σύνδεση ρομπότ με σημεία επαφής
    plot([end_effector1_x, contact1_global(1)], [end_effector1_y, contact1_global(2)], 'm--', 'LineWidth', 2);

    % Σχεδίαση βάσης με έντονη σήμανση
    plot(base1(1), base1(2), 'ks', 'MarkerSize', 18, 'MarkerFaceColor', 'k', 'LineWidth', 2);
    text(base1(1)-0.12, base1(2)-0.15, 'BASE 1', 'FontSize', 11, 'FontWeight', 'bold', 'Color', 'b');
    text(base1(1)-0.10, base1(2)-0.23, sprintf('(%.2f, %.2f)', base1(1), base1(2)), 'FontSize', 9, 'Color', 'b');

    % Σχεδίαση του πλαισίου αναφοράς
    plot([base1(1), base1(1)+0.2], [base1(2), base1(2)], 'b-', 'LineWidth', 1);
    plot([base1(1), base1(1)], [base1(2), base1(2)+0.2], 'b-', 'LineWidth', 1);

    title(['Robot 1 - Time: ', num2str(t(i), '%.3f'), ' s'], 'FontSize', 12);
    axis equal;
    axis([-1.5 1.5 -1.5 1.5]);
    grid on;
    xlabel('X (m)');
    ylabel('Y (m)');
    legend('Robot 1', 'End Effector', 'Body', 'Contact 1', 'Contact 2', 'Base 1', 'Location', 'best');
    hold off;

    % ----- Robot 2 -----
    subplot(1,2,2);
    hold on;

    % Σχεδίαση ρομπότ 2 (βάση στο base2)
    draw_robot_with_base(base2(1), base2(2), q2_joints(i,:), l21, l22, l23, 'r', '');

    % Σχεδίαση σημείου επαφής στο τέλος του ρομπότ
    [end_effector2_x, end_effector2_y] = get_end_effector(base2(1), base2(2), q2_joints(i,:), l21, l22, l23);
    plot(end_effector2_x, end_effector2_y, 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r', 'LineWidth', 2);

    % Σχεδίαση του σώματος
    draw_body(x_body(i), y_body(i), theta_body(i), l, w, [0.8, 0.3, 0.1]);

    % Σχεδίαση σημείων επαφής
    plot(contact2_global(1), contact2_global(2), 'co', 'MarkerSize', 12, 'MarkerFaceColor', 'c', 'LineWidth', 2);
    plot(contact1_global(1), contact1_global(2), 'mo', 'MarkerSize', 12, 'MarkerFaceColor', 'm', 'LineWidth', 2);

    % Σύνδεση ρομπότ με σημεία επαφής
    plot([end_effector2_x, contact2_global(1)], [end_effector2_y, contact2_global(2)], 'c--', 'LineWidth', 2);

    % Σχεδίαση βάσης με έντονη σήμανση
    plot(base2(1), base2(2), 'ks', 'MarkerSize', 18, 'MarkerFaceColor', 'k', 'LineWidth', 2);
    text(base2(1)-0.12, base2(2)-0.15, 'BASE 2', 'FontSize', 11, 'FontWeight', 'bold', 'Color', 'r');
    text(base2(1)-0.10, base2(2)-0.23, sprintf('(%.2f, %.2f)', base2(1), base2(2)), 'FontSize', 9, 'Color', 'r');

    % Σχεδίαση του πλαισίου αναφοράς
    plot([base2(1), base2(1)+0.2], [base2(2), base2(2)], 'r-', 'LineWidth', 1);
    plot([base2(1), base2(1)], [base2(2), base2(2)+0.2], 'r-', 'LineWidth', 1);

    title(['Robot 2 - Time: ', num2str(t(i), '%.3f'), ' s'], 'FontSize', 12);
    axis equal;
    axis([-1.5 1.5 -1.5 1.5]);
    grid on;
    xlabel('X (m)');
    ylabel('Y (m)');
    legend('Robot 2', 'End Effector', 'Body', 'Contact 2', 'Contact 1', 'Base 2', 'Location', 'best');
    hold off;

    drawnow;
    pause(0.001);
end

% ============================================
% 2. ΣΥΝΔΥΑΣΜΕΝΟ ΑΝΙΜΑΤΙΟΝ (ΟΛΑ ΜΑΖΙ)
% ============================================
figure('Position', [100, 100, 1200, 900]);

for i = 1:step_size:length(t)
    clf;
    hold on;

    % Σχεδίαση βάσεων
    plot(base1(1), base1(2), 'ks', 'MarkerSize', 20, 'MarkerFaceColor', [0.2, 0.2, 0.2], 'LineWidth', 2);
    rectangle('Position', [base1(1)-0.08, base1(2)-0.08, 0.16, 0.16], ...
              'Curvature', 0.2, 'FaceColor', [0.3, 0.3, 0.3], 'EdgeColor', 'b', 'LineWidth', 2);
    text(base1(1)-0.15, base1(2)-0.25, 'BASE 1', 'FontSize', 11, 'FontWeight', 'bold', 'Color', 'b');

    plot(base2(1), base2(2), 'ks', 'MarkerSize', 20, 'MarkerFaceColor', [0.2, 0.2, 0.2], 'LineWidth', 2);
    rectangle('Position', [base2(1)-0.08, base2(2)-0.08, 0.16, 0.16], ...
              'Curvature', 0.2, 'FaceColor', [0.3, 0.3, 0.3], 'EdgeColor', 'r', 'LineWidth', 2);
    text(base2(1)-0.15, base2(2)-0.25, 'BASE 2', 'FontSize', 11, 'FontWeight', 'bold', 'Color', 'r');

    % Σχεδίαση ρομπότ 1
    draw_robot_with_base(base1(1), base1(2), q1_joints(i,:), l11, l12, l13, 'b', '');
    [end_effector1_x, end_effector1_y] = get_end_effector(base1(1), base1(2), q1_joints(i,:), l11, l12, l13);
    plot(end_effector1_x, end_effector1_y, 'bo', 'MarkerSize', 8, 'MarkerFaceColor', 'b');

    % Σχεδίαση ρομπότ 2
    draw_robot_with_base(base2(1), base2(2), q2_joints(i,:), l21, l22, l23, 'r', '');
    [end_effector2_x, end_effector2_y] = get_end_effector(base2(1), base2(2), q2_joints(i,:), l21, l22, l23);
    plot(end_effector2_x, end_effector2_y, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');

    % Σχεδίαση σώματος
    draw_body(x_body(i), y_body(i), theta_body(i), l, w, [0.8, 0.3, 0.1]);

    % Σχεδίαση σημείων επαφής στο σώμα
    R_body = [cos(theta_body(i)), -sin(theta_body(i));
              sin(theta_body(i)), cos(theta_body(i))];

    contact1_global = R_body * contact_on_body1 + [x_body(i); y_body(i)];
    contact2_global = R_body * contact_on_body2 + [x_body(i); y_body(i)];

    % plot(contact1_global(1), contact1_global(2), 'mo', 'MarkerSize', 12, 'MarkerFaceColor', 'm', 'LineWidth', 2);
    % plot(contact2_global(1), contact2_global(2), 'co', 'MarkerSize', 12, 'MarkerFaceColor', 'c', 'LineWidth', 2);
    % text(contact1_global(1)+0.05, contact1_global(2)+0.05, 'C1', 'FontSize', 10, 'Color', 'm');
    % text(contact2_global(1)+0.05, contact2_global(2)+0.05, 'C2', 'FontSize', 10, 'Color', 'c');

    % Συνδέσεις
    % plot([end_effector1_x, contact1_global(1)], [end_effector1_y, contact1_global(2)], 'm--', 'LineWidth', 1.5);
    % plot([end_effector2_x, contact2_global(1)], [end_effector2_y, contact2_global(2)], 'c--', 'LineWidth', 1.5);

    % Σχεδίαση κέντρου μάζας
    dx = 0.05; dy = 0.03;
    com_x = x_body(i) + dx*cos(theta_body(i)) - dy*sin(theta_body(i));
    com_y = y_body(i) + dx*sin(theta_body(i)) + dy*cos(theta_body(i));
    plot(com_x, com_y, 'k*', 'MarkerSize', 15, 'LineWidth', 2);
    text(com_x+0.05, com_y+0.05, 'CoM', 'FontSize', 10, 'FontWeight', 'bold');

    % Σχεδίαση διανύσματος προσανατολισμού
    arrow_len = 0.3;
    quiver(x_body(i), y_body(i), arrow_len*cos(theta_body(i)), arrow_len*sin(theta_body(i)), ...
           0, 'k', 'LineWidth', 2, 'MaxHeadSize', 0.8);

    title(['System at Time: ', num2str(t(i), '%.3f'), ' s'], 'FontSize', 14, 'FontWeight', 'bold');
    axis equal;
    axis([-1.8 1.8 -1.8 1.8]);
    grid on;
    xlabel('X (m)');
    ylabel('Y (m)');

    legend({'Base 1', 'Base 2', 'Robot 1', 'EE1', 'Robot 2', 'EE2', ...
        'Body','CoM', 'Orientation'}, ...
       'Location', 'northeast', 'FontSize', 9);

    hold off;
    drawnow;
    pause(0.001);
end



%% ============================================
%% ΥΠΟΛΟΓΙΣΜΟΣ ΣΦΑΛΜΑΤΩΝ ΠΑΡΑΚΟΛΟΥΘΗΣΗΣ
%% ============================================

% 1. Σφάλματα αντικειμένου (θέση, ταχύτητα, προσανατολισμός)
e_x = q(:,1) - x_d';
e_y = q(:,2) - y_d';
e_theta = q(:,3) - theta_d';

e_x_dot = q(:,4) - x_dot_d';
e_y_dot = q(:,5) - y_dot_d';
e_theta_dot = q(:,6) - theta_dot_d';

% 2. Σφάλματα θέσης και ταχύτητας end-effectors
% Υπολογισμός πραγματικών θέσεων end-effectors για κάθε χρονική στιγμή
p1_real = zeros(length(t), 2);
p2_real = zeros(length(t), 2);
p1_real_dot = zeros(length(t), 2);
p2_real_dot = zeros(length(t), 2);

% Υπολογισμός επιθυμητών θέσεων end-effectors
p1_desired = zeros(length(t), 2);
p2_desired = zeros(length(t), 2);
p1_desired_dot = zeros(length(t), 2);
p2_desired_dot = zeros(length(t), 2);

for i = 1:length(t)
    % Πραγματικές θέσεις end-effectors
    [p1_real(i,1), p1_real(i,2)] = get_end_effector(base1(1), base1(2), q1_joints(i,:), l11, l12, l13);
    [p2_real(i,1), p2_real(i,2)] = get_end_effector(base2(1), base2(2), q2_joints(i,:), l21, l22, l23);
    
    % Πραγματικές ταχύτητες end-effectors (από το q)
    J1_current = Jacobian(q1_joints(i,:), l11, l12, l13);
    J2_current = Jacobian(q2_joints(i,:), l21, l22, l23);
    
    p1_real_dot(i,:) = (J1_current * q(i,17:19)')';
    p2_real_dot(i,:) = (J2_current * q(i,20:22)')';
    
    % Επιθυμητές θέσεις end-effectors (από την τροχιά και τα s1, s2)
    theta_d_i = theta_d(i);
    R_des_i = [cos(theta_d_i), -sin(theta_d_i); sin(theta_d_i), cos(theta_d_i)];
    
    p1_desired(i,:) = [x_d(i); y_d(i)] + R_des_i * [s1(i); -w/2];
    p2_desired(i,:) = [x_d(i); y_d(i)] + R_des_i * [l/2; s2(i)];
    
    % Επιθυμητές ταχύτητες end-effectors
    R_des_dot_i = theta_dot_d(i) * [-sin(theta_d_i), -cos(theta_d_i); cos(theta_d_i), -sin(theta_d_i)];
    p1_desired_dot(i,:) = [x_dot_d(i); y_dot_d(i)] + R_des_dot_i * [s1(i); -w/2];
    p2_desired_dot(i,:) = [x_dot_d(i); y_dot_d(i)] + R_des_dot_i * [l/2; s2(i)];
end

% 3. Σφάλματα end-effectors (θέση και ταχύτητα)
e_p1 = p1_real - p1_desired;
e_p2 = p2_real - p2_desired;
e_p1_dot = p1_real_dot - p1_desired_dot;
e_p2_dot = p2_real_dot - p2_desired_dot;

% Ευκλείδεια νόρμα σφαλμάτων θέσης end-effectors
e_p1_norm = sqrt(e_p1(:,1).^2 + e_p1(:,2).^2);
e_p2_norm = sqrt(e_p2(:,1).^2 + e_p2(:,2).^2);

%% ============================================
%% ΣΧΕΔΙΑΣΗ ΣΦΑΛΜΑΤΩΝ (Ελληνικοί τίτλοι, LaTeX σε labels και legends)
%% ============================================

% Σφάλματα θέσης αντικειμένου
figure('Position', [100, 100, 1200, 800]);
subplot(2,3,1);
plot(t, e_x, 'b-', 'LineWidth', 1.5);
title('Σφάλμα X (θέση)', 'FontSize', 14);
xlabel('$t$ (s)', 'Interpreter', 'latex');
ylabel('$e_x$ (m)', 'Interpreter', 'latex');
grid on;

subplot(2,3,2);
plot(t, e_y, 'b-', 'LineWidth', 1.5);
title('Σφάλμα Y (θέση)', 'FontSize', 14);
xlabel('$t$ (s)', 'Interpreter', 'latex');
ylabel('$e_y$ (m)', 'Interpreter', 'latex');
grid on;

subplot(2,3,3);
plot(t, e_theta, 'b-', 'LineWidth', 1.5);
title('Σφάλμα προσανατολισμού', 'FontSize', 14);
xlabel('$t$ (s)', 'Interpreter', 'latex');
ylabel('$e_\theta$ (rad)', 'Interpreter', 'latex');
grid on;

% Σφάλματα ταχύτητας αντικειμένου
subplot(2,3,4);
plot(t, e_x_dot, 'r-', 'LineWidth', 1.5);
title('Σφάλμα X (ταχύτητα)', 'FontSize', 14);
xlabel('$t$ (s)', 'Interpreter', 'latex');
ylabel('$e_{\dot{x}}$ (m/s)', 'Interpreter', 'latex');
grid on;

subplot(2,3,5);
plot(t, e_y_dot, 'r-', 'LineWidth', 1.5);
title('Σφάλμα Y (ταχύτητα)', 'FontSize', 14);
xlabel('$t$ (s)', 'Interpreter', 'latex');
ylabel('$e_{\dot{y}}$ (m/s)', 'Interpreter', 'latex');
grid on;

subplot(2,3,6);
plot(t, e_theta_dot, 'r-', 'LineWidth', 1.5);
title('Σφάλμα γωνιακής ταχύτητας', 'FontSize', 14);
xlabel('$t$ (s)', 'Interpreter', 'latex');
ylabel('$e_{\dot{\theta}}$ (rad/s)', 'Interpreter', 'latex');
grid on;
sgtitle('Σφάλματα παρακολούθησης αντικειμένου', 'FontSize', 16, 'FontWeight', 'bold');

% Σφάλματα end-effectors
figure('Position', [100, 100, 1200, 800]);

% Robot 1 - Σφάλματα θέσης
subplot(2,2,1);
plot(t, e_p1(:,1), 'b-', 'LineWidth', 1.5);
hold on;
plot(t, e_p1(:,2), 'r-', 'LineWidth', 1.5);
plot(t, e_p1_norm, 'k--', 'LineWidth', 1.5);
title('Σφάλματα θέσης - Βραχίονας 1', 'FontSize', 14);
xlabel('$t$ (s)', 'Interpreter', 'latex');
ylabel('$e_p$ (m)', 'Interpreter', 'latex');
legend('$e_x$', '$e_y$', '$||\mathbf{e}_{p1}||$', 'Location', 'best', 'Interpreter', 'latex');
grid on;

% Robot 1 - Σφάλματα ταχύτητας
subplot(2,2,2);
plot(t, e_p1_dot(:,1), 'b-', 'LineWidth', 1.5);
hold on;
plot(t, e_p1_dot(:,2), 'r-', 'LineWidth', 1.5);
title('Σφάλματα ταχύτητας - Βραχίονας 1', 'FontSize', 14);
xlabel('$t$ (s)', 'Interpreter', 'latex');
ylabel('$e_{\dot{p}}$ (m/s)', 'Interpreter', 'latex');
legend('$e_x$', '$e_y$', 'Location', 'best', 'Interpreter', 'latex');
grid on;

% Robot 2 - Σφάλματα θέσης
subplot(2,2,3);
plot(t, e_p2(:,1), 'b-', 'LineWidth', 1.5);
hold on;
plot(t, e_p2(:,2), 'r-', 'LineWidth', 1.5);
plot(t, e_p2_norm, 'k--', 'LineWidth', 1.5);
title('Σφάλματα θέσης - Βραχίονας 2', 'FontSize', 14);
xlabel('$t$ (s)', 'Interpreter', 'latex');
ylabel('$e_p$ (m)', 'Interpreter', 'latex');
legend('$e_x$', '$e_y$', '$||\mathbf{e}_{p2}||$', 'Location', 'best', 'Interpreter', 'latex');
grid on;

% Robot 2 - Σφάλματα ταχύτητας
subplot(2,2,4);
plot(t, e_p2_dot(:,1), 'b-', 'LineWidth', 1.5);
hold on;
plot(t, e_p2_dot(:,2), 'r-', 'LineWidth', 1.5);
title('Σφάλματα ταχύτητας - Βραχίονας 2', 'FontSize', 14);
xlabel('$t$ (s)', 'Interpreter', 'latex');
ylabel('$e_{\dot{p}}$ (m/s)', 'Interpreter', 'latex');
legend('$e_x$', '$e_y$', 'Location', 'best', 'Interpreter', 'latex');
grid on;
sgtitle('Σφάλματα παρακολούθησης End-Effectors', 'FontSize', 16, 'FontWeight', 'bold');

%% ============================================
%% ΕΚΤΥΠΩΣΗ ΣΤΑΤΙΣΤΙΚΩΝ ΣΦΑΛΜΑΤΩΝ
%% ============================================

fprintf('\n========== ΣΤΑΤΙΣΤΙΚΑ ΣΦΑΛΜΑΤΩΝ ==========\n\n');

% Σφάλματα αντικειμένου (θέση)
fprintf('--- ΑΝΤΙΚΕΙΜΕΝΟ (Θέση) ---\n');
fprintf('e_x: RMS = %.4e m,  Max = %.4e m\n', rms(e_x), max(abs(e_x)));
fprintf('e_y: RMS = %.4e m,  Max = %.4e m\n', rms(e_y), max(abs(e_y)));
fprintf('e_theta: RMS = %.4e rad,  Max = %.4e rad\n', rms(e_theta), max(abs(e_theta)));

% Σφάλματα αντικειμένου (ταχύτητα)
fprintf('\n--- ΑΝΤΙΚΕΙΜΕΝΟ (Ταχύτητα) ---\n');
fprintf('e_x_dot: RMS = %.4e m/s,  Max = %.4e m/s\n', rms(e_x_dot), max(abs(e_x_dot)));
fprintf('e_y_dot: RMS = %.4e m/s,  Max = %.4e m/s\n', rms(e_y_dot), max(abs(e_y_dot)));
fprintf('e_theta_dot: RMS = %.4e rad/s,  Max = %.4e rad/s\n', rms(e_theta_dot), max(abs(e_theta_dot)));

% Σφάλματα end-effectors
fprintf('\n--- END-EFFECTOR 1 ---\n');
fprintf('e_p1: RMS = %.4e m,  Max = %.4e m\n', rms(e_p1_norm), max(e_p1_norm));
fprintf('e_p1_x: RMS = %.4e m,  Max = %.4e m\n', rms(e_p1(:,1)), max(abs(e_p1(:,1))));
fprintf('e_p1_y: RMS = %.4e m,  Max = %.4e m\n', rms(e_p1(:,2)), max(abs(e_p1(:,2))));

fprintf('\n--- END-EFFECTOR 2 ---\n');
fprintf('e_p2: RMS = %.4e m,  Max = %.4e m\n', rms(e_p2_norm), max(e_p2_norm));
fprintf('e_p2_x: RMS = %.4e m,  Max = %.4e m\n', rms(e_p2(:,1)), max(abs(e_p2(:,1))));
fprintf('e_p2_y: RMS = %.4e m,  Max = %.4e m\n', rms(e_p2(:,2)), max(abs(e_p2(:,2))));

fprintf('\n==========================================\n');