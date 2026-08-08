clear; clc; close all;

% Χρονικές παράμετροι
tf = 10;           % Συνολικός χρόνος κίνησης (sec)
dt = 0.001;         % Βήμα χρόνου
t = 0:dt:tf;        % Διάνυσμα χρόνου



% % Συντελεστές για το X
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
% y_ddot_d = 2*a2_y + 6*a3_y*t + 12*a4_y*t.^2 + 20*a5_y*t.^3;                 % Γραμμική επιτάχυνση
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
omega = pi/20 ;


x_d = R*cos(omega*t);
y_d = R*sin(omega*t);

x_dot_d = -R*omega*sin(omega*t);
y_dot_d = R*omega*cos(omega*t);

x_ddot_d = -R*omega^2*cos(omega*t);
y_ddot_d = -R*(omega^2)*sin(omega*t);


theta_start = 0;          % αρχική γωνία (rad)
theta_end   = pi/2.5;       % τελική γωνία (rad)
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




x = x_d(1); y = y_d(1); theta = theta_d(1);
x_dot = 0; y_dot = 0; theta_dot = 0;


q_0 = [x;y;theta;x_dot;y_dot;theta_dot;0;0;5;0.2];


gamma = 10*eye(4);

s1 = [0];
s2 = [0];

options = odeset('MaxStep',0.001);
[t,q]=ode15s(@(t,q)odefun(t,q,gamma,s1,s2),[0:0.001:tf],q_0,options);

u = zeros(length(t),3);
fr = zeros(length(t),3);
s1 = zeros(length(t),1);
s2 = zeros(length(t),1);
for i = 1:length(t)
    [u(i,:),fr(i,:),s1(i,:),s2(i,:)]=getcontrolinput(q(i,:)',t(i)',gamma,s1,s2);
end


writematrix(u(:,1),'f1.dat');
writematrix(u(:,2),'f2.dat');
writematrix(u(:,3),'tau.dat');


figure();
plot(t,u(:,1),LineWidth=1.5);
xlabel('t');
title('f_1','Interpreter','tex');
grid on;


figure();
plot(t,u(:,2),LineWidth=1.5);
xlabel('t');
title('f_2','Interpreter','tex');
grid on;


figure();
plot(t,u(:,3),LineWidth=1.5);
xlabel('t');
title('τ','Interpreter','tex');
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

step = 3000; 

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



J = ones(length(t),1);

figure();
plot(t,q(:,9),LineWidth=1.5);
hold on;
plot(t,J*4,LineWidth=1.5,Color="red",LineStyle="--");
title("Mass estimation");
legend(["$\hat{m}$","m"],Interpreter="latex",FontSize=12);
grid on;

figure();
plot(t,q(:,10),LineWidth=1.5);
hold on;
plot(t,J*0.0803,LineWidth=1.5,Color="red",LineStyle="--");
title("Iz estimation");
legend(["$\hat{I}_z$","Iz"],Interpreter="latex",FontSize=12);
grid on;


figure();
plot(t,q(:,7),LineWidth=1.5);
hold on;
plot(t,J*0.2,LineWidth=1.5,Color="red",LineStyle="--");
title("dx estimation");
legend(["$\hat{d}x$","dx"],Interpreter="latex",FontSize=12);
grid on;

figure();
plot(t,q(:,8),LineWidth=1.5);
hold on;
plot(t,J*0.12,LineWidth=1.5,Color="red",LineStyle="--");
title("dy estimation");
legend(["$\hat{d}y$","dy"],Interpreter="latex",FontSize=12);
grid on;



limit11 = -0.2*ones(length(t),1);
limit12 = 0.2*ones(length(t),1);

figure();
plot(t,s1,'LineWidth',1.2);
hold on;
plot(t,limit11,'LineWidth',1.2,'Color','g');
plot(t,limit12,'LineWidth',1.2,'Color','g');

title('$s_1$','Interpreter','latex');

legend('$s_1$', ...
       '$-\frac{l}{2}$', ...
       '$\frac{l}{2}$', ...
       'Interpreter','latex', ...
       'Location','best',FontSize=12);

ylim([-0.3 0.3]);
grid on;

limit21 = -0.1*ones(length(t),1);
limit22 = 0.1*ones(length(t),1);

figure();
plot(t,s2,'LineWidth',1.2);
hold on;
plot(t,limit21,'LineWidth',1.2,'Color','g');
plot(t,limit22,'LineWidth',1.2,'Color','g');

title('$s_2$','Interpreter','latex');

legend('$s_2$', ...
       '$-\frac{w}{2}$', ...
       '$\frac{w}{2}$', ...
       'Interpreter','latex', ...
       'Location','best',FontSize=12);

ylim([-0.3 0.3]);
grid on;


%% Error plots

figure();
plot(t,q(:,1)-x_d',LineWidth=1.5);
title("Error x-axis position tracking");
legend(["$e_{x}$"],Interpreter="latex",FontSize=12);
grid on;


figure();
plot(t,q(:,2)-y_d',LineWidth=1.5);
title("Error y-axis position tracking");
legend(["$e_{y}$"],Interpreter="latex",FontSize=12);
grid on;


figure();
plot(t,q(:,3)-theta_d',LineWidth=1.5);
title("Orientation error tracking");
legend(["$e_{\theta}$"],Interpreter="latex",FontSize=12);
grid on;

figure();
plot(t,q(:,4)-x_dot_d',LineWidth=1.5);
title("x-axis error velocity tracking");
legend(["$e_{\dot{x}}$"],Interpreter="latex",FontSize=12);
grid on;

figure();
plot(t,q(:,5)-y_dot_d',LineWidth=1.5);
title("y-axis error velocity tracking");
legend(["$e_{\dot{y}}$"],Interpreter="latex",FontSize=12);
grid on;

figure();
plot(t,q(:,6)-theta_dot_d',LineWidth=1.5);
title("Orientation error tracking");
legend(["$e_{\dot{\theta}}$"],Interpreter="latex",FontSize=12);
grid on;


function [u,fr,s1,s2] = getcontrolinput(q,t,gamma,s1,s2)


    dx = 0.05;
    dy = 0.03;

    v = [q(4) - q(6)*dx*sin(q(3)) - q(6)*dy*cos(q(3));
         q(5) + q(6)*dx*cos(q(3)) - q(6)*dy*sin(q(3));
         q(6)];

    fr = getfriction(v);

    l = 0.4;
    w = 0.2;
    m = 4.0;
    Iz = (1/12)*m*(l^2+w^2)+m*(dx^2+dy^2);

    % dq = zeros(11,1);

    % states
    x = q(1);
    y = q(2);
    theta = q(3);

    x_dot = q(4);
    y_dot = q(5);
    theta_dot = q(6);


    mdx_hat = q(7);
    mdy_hat = q(8);
    m_hat = q(9);
    Iz_hat = q(10);



    M = [m , 0  , (-dx*sin(theta)-dy*cos(theta))*m;
         0 , m  , (dx*cos(theta)-dy*sin(theta))*m;
          (-dx*sin(theta)-dy*cos(theta))*m , (dx*cos(theta)-dy*sin(theta))*m  ,Iz];

    C = [0 , 0 , (-dx*cos(theta)+dy*sin(theta))*m*theta_dot;
         0 , 0 , (-dx*sin(theta)-dy*cos(theta))*m*theta_dot;
         0 , 0 , 0];
    
    [x_d,y_d,theta_d,x_dotd,y_dotd,theta_dotd,x_ddotd,y_ddotd,theta_ddotd] = getInstance(t);

    R1 = [-sin(theta) , -cos(theta) , 0;
           cos(theta) , -sin(theta) , 0;
               0      ,      0      , 1];


    e = [x-x_d;y-y_d;theta-theta_d];
    e_dot = [x_dot - x_dotd;y_dot-y_dotd;theta_dot-theta_dotd];

    Lambda =  10*[10,0,0;0,10,0;0,0,10];   
    K = 10*[6,0,0;0,6,0;0,0,6];

    s = e_dot +Lambda*e;

    qr_dot = [x_ddotd;y_ddotd;theta_ddotd]-Lambda*e_dot;
    qr = [x_dotd;y_dotd;theta_dotd]-Lambda*e;

    Y = [qr_dot(1) , -qr_dot(3)*sin(theta) - theta_dot*qr(3)*cos(theta) , qr_dot(3)*cos(theta)+theta_dot*qr(3)*sin(theta) ,0 ;
         qr_dot(2) , qr_dot(3)*cos(theta) - theta_dot*qr(3)*sin(theta) , -qr_dot(3)*sin(theta)-theta_dot*qr(3)*cos(theta) ,0 ;
            0      ,                    -sin(theta)*qr_dot(1)+cos(theta)*qr_dot(2)                        ,                     -cos(theta)*qr_dot(1)-sin(theta)*qr_dot(2)                   , qr_dot(3)];

    parameters = [m_hat;mdx_hat;mdy_hat;Iz_hat];
    sgn = sat(s,0.00001);
    parameters_dot = - gamma*Y'*s;
    u = R1'*(Y*parameters - K*s - 157*sgn);

    weights = [1,0.1];

     s1(end+1) = 0;
     s2(end+1) = 0;


     for j = 1:2
        gamma1 = 1;
        d = vector(u(1),u(2),s1(end-1),s2(end-1),weights(1),weights(2),0.001,s1(end),s2(end),u(3));




        if s1(end) < -0.2
            s1(end) = -0.2;
        end
        if s1(end) > 0.2
            s1(end) = 0.2;
        end
        if s1(end)<=0.2 && s1(end)>=-0.2
            s1(end) = s1(end) +gamma1*d(1);
        end

        if s2(end) < -0.1
            s2(end) = -0.1;
        end
        if s2(end) > 0.1
            s2(end) = 0.1;
        end
        if s2(end)<=0.1 && s2(end)>=-0.1
            s2(end) = s2(end) +gamma1*d(2);
        end
    end


   u(3) = s1(end)*u(1)+s2(end)*u(2);
   s1 = s1(end);
   s2 = s2(end);
end









function dq = odefun(t,q,gamma,s1,s2)

    
    dx = 0.05;
    dy = 0.03;

    v = [q(4) - q(6)*dx*sin(q(3)) - q(6)*dy*cos(q(3));
         q(5) + q(6)*dx*cos(q(3)) - q(6)*dy*sin(q(3));
         q(6)];

    fr = getfriction(v);

    l = 0.4;
    w = 0.2;
    m = 4.0;
    Iz = (1/12)*m*(l^2+w^2)+m*(dx^2+dy^2);

    % dq = zeros(11,1);

    % states
    x = q(1);
    y = q(2);
    theta = q(3);

    x_dot = q(4);
    y_dot = q(5);
    theta_dot = q(6);


    mdx_hat = q(7);
    mdy_hat = q(8);
    m_hat = q(9);
    Iz_hat = q(10);



    M = [m , 0  , (-dx*sin(theta)-dy*cos(theta))*m;
         0 , m  , (dx*cos(theta)-dy*sin(theta))*m;
          (-dx*sin(theta)-dy*cos(theta))*m , (dx*cos(theta)-dy*sin(theta))*m  ,Iz];

    C = [0 , 0 , (-dx*cos(theta)+dy*sin(theta))*m*theta_dot;
         0 , 0 , (-dx*sin(theta)-dy*cos(theta))*m*theta_dot;
         0 , 0 , 0];
    
    [x_d,y_d,theta_d,x_dotd,y_dotd,theta_dotd,x_ddotd,y_ddotd,theta_ddotd] = getInstance(t);

    R1 = [-sin(theta) , -cos(theta) , 0;
           cos(theta) , -sin(theta) , 0;
               0      ,      0      , 1];


    e = [x-x_d;y-y_d;theta-theta_d];
    e_dot = [x_dot - x_dotd;y_dot-y_dotd;theta_dot-theta_dotd];

    Lambda =  10*[10,0,0;0,10,0;0,0,10];   
    K = 10*[6,0,0;0,6,0;0,0,6];

    s = e_dot +Lambda*e;

    qr_dot = [x_ddotd;y_ddotd;theta_ddotd]-Lambda*e_dot;
    qr = [x_dotd;y_dotd;theta_dotd]-Lambda*e;

    Y = [qr_dot(1) , -qr_dot(3)*sin(theta) - theta_dot*qr(3)*cos(theta) , qr_dot(3)*cos(theta)+theta_dot*qr(3)*sin(theta) ,0 ;
         qr_dot(2) , qr_dot(3)*cos(theta) - theta_dot*qr(3)*sin(theta) , -qr_dot(3)*sin(theta)-theta_dot*qr(3)*cos(theta) ,0 ;
            0      ,                    -sin(theta)*qr_dot(1)+cos(theta)*qr_dot(2)                        ,                     -cos(theta)*qr_dot(1)-sin(theta)*qr_dot(2)                   , qr_dot(3)];

    parameters = [m_hat;mdx_hat;mdy_hat;Iz_hat];
    sgn = sat(s,0.00001);
    parameters_dot = - gamma*Y'*s;
    u = R1'*(Y*parameters - K*s - 157*sgn);

    weights = [1,0.1];

    
    
     s1(end+1) = 0;
     s2(end+1) = 0;

    for j = 1:2
        gamma = 1;
        d = vector(u(1),u(2),s1(end-1),s2(end-1),weights(1),weights(2),0.001,s1(end),s2(end),u(3));




        if s1(end) < -0.2
            s1(end) = -0.2;
        end
        if s1(end) > 0.2
            s1(end) = 0.2;
        end
        if s1(end)<=0.2 && s1(end)>=-0.2
            s1(end) = s1(end) +gamma*d(1);
        end

        if s2(end) < -0.1
            s2(end) = -0.1;
        end
        if s2(end) > 0.1
            s2(end) = 0.1;
        end
        if s2(end)<=0.1 && s2(end)>=-0.1
            s2(end) = s2(end) +gamma*d(2);
        end
    end

    s1 = [s1 s1(end)];
    s2 = [s2 s2(end)];

    global count 
    count = count+1;



    u(3) = s1(end)*u(1)+s2(end)*u(2);



    fr_1 = [fr(1);fr(2);fr(3)-(dx*sin(theta)+dy*cos(theta))*fr(1)+(dx*cos(theta)-dy*sin(theta))*fr(2)];


    dq(1) = q(4);
    dq(2) = q(5);
    dq(3) = q(6);
    dq(4:6) = inv(M)*(R1*u+fr_1-C*[q(4);q(5);q(6)]);
   
    

    % -------------------------
    % ADAPTATION (RAW LAWS)
    % -------------------------
    phi_m  = parameters_dot(1);
    phi_mdx  = parameters_dot(2);
    phi_mdy = parameters_dot(3);
    phi_Iz = parameters_dot(4);

    % -------------------------
    % PROJECTION BOUNDS
    % -------------------------
    m_min = 2;   m_max = 10;
    b_min = -2.5; b_max = 2.5;
    d_min = -2.5;  d_max = 2.5;
    L_min = 0.12; L_max = 10;

    % -------------------------
    % PROJECTION (IN-LINE)
    % -------------------------

    % MASS
    if (m_hat >= m_max && phi_m > 0)
        dq(9) = 0;
    elseif (m_hat <= m_min && phi_m < 0)
        dq(9) = 0;
    else
        dq(9) = phi_m;
    end

    % b
    if (mdx_hat >= b_max && phi_mdx > 0)
        dq(7) = 0;
    elseif (mdx_hat <= b_min && phi_mdx < 0)
        dq(7) = 0;
    else
        dq(7) = phi_mdx;
    end

    % d1
    if (mdy_hat >= d_max && phi_mdy > 0)
        dq(8) = 0;
    elseif (mdy_hat <= d_min && phi_mdy < 0)
        dq(8) = 0;
    else
        dq(8) = phi_mdy;
    end

    % d2
    if (Iz_hat >= L_max && phi_Iz > 0)
        dq(10) = 0;
    elseif (Iz_hat <= L_min && phi_Iz < 0)
        dq(10) = 0;
    else
        dq(10) = phi_Iz;
    end

    dq = dq';


    % disp(length(s1));
    % disp(t);
    disp(t);
end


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

        epsilon = 0.01; % Κατώφλι ευστάθειας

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


function [x_d,y_d,theta_d,x_dotd,y_dotd,theta_dotd,x_ddotd,y_ddotd,theta_ddotd] = getInstance(t)
% 
%     tf = 8;
% 
%     x_start = 0;
%     y_start = 0;
% 
%     x_end = -0.4;
%     y_end = 0.2;
% 
%     a0_x = x_start;
%     a1_x = 0;
%     a2_x = 0;
%     a3_x = 10*(x_end - x_start) / tf^3;
%     a4_x = -15*(x_end - x_start) / tf^4;
%     a5_x = 6*(x_end - x_start) / tf^5;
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
% x_d      = a0_x + a1_x*t + a2_x*t^2 + a3_x*t^3 + a4_x*t^4 + a5_x*t^5;
% x_dotd  = a1_x + 2*a2_x*t + 3*a3_x*t^2 + 4*a4_x*t^3 + 5*a5_x*t^4;
% x_ddotd = 2*a2_x + 6*a3_x*t + 12*a4_x*t^2 + 20*a5_x*t^3;
% 
% y_d      = a0_y + a1_y*t + a2_y*t^2 + a3_y*t^3 + a4_y*t.^4 + a5_y*t^5;
% y_dotd  = a1_y + 2*a2_y*t + 3*a3_y*t^2 + 4*a4_y*t^3 + 5*a5_y*t^4;
% y_ddotd = 2*a2_y + 6*a3_y*t + 12*a4_y*t^2 + 20*a5_y*t^3;
% 
% 
%     theta_start = 0;
%     theta_end = pi/6;
% 
%     s_poly = 10*(t/tf)^3 - 15*(t/tf)^4 + 6*(t/tf)^5;
%     ds_poly = (30*(t/tf)^2 - 60*(t/tf)^3 + 30*(t/tf)^4)/tf;
%     dds_poly = (60*(t/tf) - 180*(t/tf)^2 + 120*(t/tf)^3)/(tf^2);
% 
%     theta_d = theta_start + (theta_end - theta_start)*s_poly;
%     theta_dotd = (theta_end - theta_start)*ds_poly;
%     theta_ddotd = (theta_end - theta_start)*dds_poly;


    R=0.7;
    omega = pi/20;

    x_d = R*cos(omega*t);
    y_d = R*sin(omega*t);

    x_dotd = -R*omega*sin(omega*t);
    y_dotd = R*omega*cos(omega*t);

    x_ddotd = -R*omega^2*cos(omega*t);
    y_ddotd = -R*omega^2*sin(omega*t);



theta_start = 0;          % αρχική γωνία (rad)
theta_end   = pi/2.5;       % τελική γωνία (rad)
T           = 10;        % συνολικός χρόνος (sec)

%% Συντελεστές πολυωνύμου 5ου βαθμού
a0 = theta_start;
a1 = 0;
a2 = 0;
a3 = 10*(theta_end - theta_start) / T^3;
a4 = -15*(theta_end - theta_start) / T^4;
a5 = 6*(theta_end - theta_start) / T^5;


%% Υπολογισμός τροχιάς και παραγώγων
theta_d     = a0 + a1*t + a2*t^2 + a3*t^3 + a4*t^4 + a5*t^5;
theta_dotd = a1 + 2*a2*t + 3*a3*t^2 + 4*a4*t^3 + 5*a5*t^4;
theta_ddotd = 2*a2 + 6*a3*t + 12*a4*t^2 + 20*a5*t^3;

end


function y = sat(x, phi)
    y = zeros(size(x));

    for i = 1:length(x)

        if abs(x(i)) <= phi
            y(i) = x(i)/phi;
        else
            y(i) = sign(x(i));
        end

    end
end

function d = vector(f1,f2,s1_prev,s2_prev,w1,w2,mk,s1,s2,tau)
    
    H = [w1*f1^2+w2,w1*f1*f2;w1*f1*f2,w1*f2^2+w2];
    g = -[w1*f1*tau+w2*s1_prev;w1*f2*tau+w2*s2_prev];
    d = -(H+mk*eye(2))^(-1)*(H*[s1;s2]+g);
end

function J = ObjectiveFunction(f1,f2,tau,s1,s2,s1_prev,s2_prev,w1,w2)
    
    J = (0.5)*w1*(f1*s1+f2*s2-tau)^2 + 0.5*w2*(s1-s1_prev)^2+0.5*w2*(s2-s2_prev)^2; 
end