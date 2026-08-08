clear; clc; close all;

%% ================= PARAMETERS (REAL PLANT) =================
m  = 10;

w_body = 0.4;
h_body = 0.4;

Iz = (1/12)*(m)*(w_body^2+h_body^2);

params_real = [m; Iz; w_body; h_body]; % Φυσικές παράμετροι πραγματικού συστήματος
Ts = 0.001;
Tsim = 1;
Nsim = round(Tsim/Ts)+1;

%% ================= TRAJECTORY =================
[x_ref,y_ref,dx_ref,dy_ref,theta_ref,dtheta_ref] = getCircleTrajectory(Tsim,3,pi/3,Ts,pi/5);
xref_full = [x_ref;
             y_ref;
             theta_ref;
             dx_ref;
             dy_ref;
             dtheta_ref];

%% ================= INITIAL CONDITIONS =================
x = [x_ref(1);y_ref(1);theta_ref(1);dx_ref(1);dy_ref(1);dtheta_ref(1)];
x_hat = 10*[1.1;1;1;1;1;1];
a_hat = 20;
b_hat = 2;
gamma1 = 1;
gamma2 = 1;
fr = zeros(3,1);

%% ================= NLMPC SETUP =================
nx = 6;
nu = 4;
nlobj = nlmpc(nx, nx, nu);
nlobj.Ts = Ts;
nlobj.PredictionHorizon = 5;
nlobj.ControlHorizon    = 2;

% Ρυθμίσεις Solver
nlobj.Optimization.SolverOptions.MaxIterations = 80;
nlobj.Optimization.SolverOptions.StepTolerance = 1e-3;
nlobj.Optimization.SolverOptions.OptimalityTolerance = 1e-2;


% Σύνδεση Μοντέλου Προβλέψεων (Χρησιμοποιεί τις εκτιμήσεις a_hat, b_hat ως παραμέτρους)
nlobj.Model.StateFcn = @(x, u) dynamicsDT(x, u, params_real, Ts);
nlobj.Model.IsContinuousTime = false;

%% ================= WEIGHTS =================
nlobj.Weights.OutputVariables          = [50000 50000 120 20000 20000 500];
nlobj.Weights.ManipulatedVariables     = [1 1 0.1 0.1];
nlobj.Weights.ManipulatedVariablesRate = [10 10 1 1];

%% ================= INPUT & CUSTOM CONSTRAINTS =================
% Όρια στις μεταβλητές εισόδου αν υπάρχουν (π.χ. θετικές δυνάμεις f1, f2)
nlobj.MV(1).Min = -w_body/2.5; nlobj.MV(1).Max = w_body/2.5;
nlobj.MV(2).Min = -h_body/2.5; nlobj.MV(2).Max = h_body/2.5;
nlobj.MV(3).Min = 0;  nlobj.MV(3).Max = 1000;
nlobj.MV(4).Min = 0;  nlobj.MV(4).Max = 1000;

% Προσαρμοσμένοι περιορισμοί επαφής (Contact Constraints) στον ορίζοντα πρόβλεψης
nlobj.Optimization.CustomIneqConFcn = @(X, U, e, data) contactConstraints(X, U, w_body, h_body);
x = [x_ref(1);y_ref(1);theta_ref(1);dx_ref(1);dy_ref(1);dtheta_ref(1)];
u_prev = [0;0;0;0];
%% ================= STORAGE =================
Xlog = zeros(6, Nsim);
Ulog = zeros(4, Nsim);
solveTime = zeros(Nsim, 1);
X_hatlog = zeros(6,Nsim);

%% ================= MAIN LOOP =================
alpha_ident = 10*ones(6,1); 
profile on 

for k = 1:Nsim
    %% =====================================================
    %% STEP 1 — IDENTIFICATION (FIRST)
    %% =====================================================

    fr = friction(x(4:6), 0.63, w_body, h_body, 1/a_hat, 0.4);

    [x_hat, a_hat, b_hat] = IdentificationSystem( ...
        x, x_hat, u_prev, params_real, Ts, fr, ...
        a_hat, b_hat, gamma1, gamma2, alpha_ident);
    theta_hat = [a_hat; b_hat];
    
    
    %% =====================================================
    %% STEP 3 — NLMPC MOVE (USES θ̂ AS MODEL PARAMETER)
    %% =====================================================
    Np = nlobj.PredictionHorizon;
    bref = zeros(Np, nx);
    for i = 1:Np
        idx = min(k+i, size(xref_full, 2));
        bref(i, :) = xref_full(:, idx)';
    end
    
    % Ορισμός της τρέχουσας εκτίμησης παραμέτρων για το εσωτερικό μοντέλο του NLMPC

    tic;
    [u,~,info] = nlmpcmove(nlobj, x, u_prev, bref);
    solveTime(k) = toc;
    
    %% =====================================================
    %% STEP 4 — APPLY TO REAL PLANT
    %% =====================================================
    x = dynamicsDT(x, u, params_real, Ts);
    
    %% =====================================================
    %% STEP 5 — UPDATE MEMORY & LOGGING
    %% =====================================================
    u_prev = u;
    u0 = u;
    Xlog(:, k) = x;
    Ulog(:, k) = u;
    X_hatlog(:,k) = x_hat;

    disp(['Iter: ', num2str(k)])
    disp(['Cost: ', num2str(info.Cost)])
    disp(['Iterations: ', num2str(info.Iterations)])
    disp(['ExitFlag: ', num2str(info.ExitFlag)])
    disp('-----------------------------')

end

E = Xlog - X_hatlog;


%% ================= PERFORMANCE METRICS =================
meanTime = mean(solveTime);
maxTime  = max(solveTime);
disp('================ NLMPC TIMING =================')
disp(['Mean solve time = ', num2str(meanTime*1000), ' ms'])
disp(['Max solve time  = ', num2str(maxTime*1000), ' ms'])
disp(['Sampling time Ts = ', num2str(Ts*1000), ' ms'])
if maxTime < Ts
    disp('✔ REAL-TIME FEASIBLE')
else
    disp('❌ NOT REAL-TIME FEASIBLE')
end

%% ================= PLOTS =================
figure;
plot(Xlog(1,:), Xlog(2,:), 'b', 'LineWidth', 1.5); hold on;
plot(xref_full(1,:), xref_full(2,:), 'r--', 'LineWidth', 1.5);
grid on; axis equal;
legend('NLMPC Adaptive System', 'Reference');
xlabel('X (m)'); ylabel('Y (m)'); title('Adaptive NLMPC Trajectory Tracking');

figure;
plot(solveTime*1000, 'LineWidth', 1.5);
grid on; xlabel('Iteration'); ylabel('Time (ms)');
title('NLMPC Execution Time per Step');

l=1:length(Xlog(1,:));

figure;
plot(l,E(1,:), 'LineWidth', 1.5); hold on;
plot(l,E(2,:), 'LineWidth', 1.5); hold on;
plot(l,E(3,:), 'LineWidth', 1.5); hold on;
plot(l,E(4,:), 'LineWidth', 1.5); hold on;
plot(l,E(5,:), 'LineWidth', 1.5); hold on;
plot(l,E(6,:), 'LineWidth', 1.5); hold on;
grid on;

for i=1:6
figure();
plot(l, Xlog(i,:), 'b', 'LineWidth', 1.5); hold on;
plot(l, xref_full(i,:), 'r--', 'LineWidth', 1.5);
grid on;
legend('NLMPC Adaptive System', 'Reference');
xlabel('X (m)'); ylabel('Y (m)'); title('Adaptive NLMPC Trajectory Tracking');
end


for i=1:4
figure();
plot(l, Ulog(i,:), 'b', 'LineWidth', 1.5);
grid on;
xlabel('X (m)'); ylabel('Y (m)'); title('Adaptive NLMPC Trajectory Tracking');
end