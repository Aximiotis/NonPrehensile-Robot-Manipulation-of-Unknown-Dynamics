clear; clc; close all;

%% ================= PARAMETERS =================
m  = 1;
Iz = 0.1;

a1 = 1;
a2 = 1;
a3 = 1;

w_body = 0.5;
h_body = 0.5;

params = [m Iz a1 a2 a3 w_body h_body];

Ts = 0.01;

%% ================= NMPC SETUP =================
nx = 6;
nu = 4;

nlobj = nlmpc(nx,nx,nu);

nlobj.Ts = Ts;
nlobj.PredictionHorizon = 3;
nlobj.ControlHorizon    = 2;

nlobj.Optimization.SolverOptions.MaxIterations = 10;
nlobj.Optimization.SolverOptions.StepTolerance = 1e-3;
nlobj.Optimization.SolverOptions.OptimalityTolerance = 1e-2;

nlobj.Model.StateFcn = @(x,u) dynamicsDT(x,u,params,Ts);
nlobj.Model.IsContinuousTime = false;

%% ================= WEIGHTS =================
nlobj.Weights.OutputVariables          = [30 30 10 5 5 2];
nlobj.Weights.ManipulatedVariables     = [0.1 0.1 0.01 0.01];
nlobj.Weights.ManipulatedVariablesRate = [1 1 0.5 0.5];

%% ================= INPUT CONSTRAINTS =================
nlobj.MV(1).Min = -5; nlobj.MV(1).Max = 5;
nlobj.MV(2).Min = -5; nlobj.MV(2).Max = 5;
nlobj.MV(3).Min = 0;  nlobj.MV(3).Max = 10;
nlobj.MV(4).Min = 0;  nlobj.MV(4).Max = 10;

nlobj.Optimization.CustomIneqConFcn = ...
    @(X,U,e,data) contactConstraints(X,U,w_body,h_body);


%% ================= INITIAL CONDITION =================
x = [1; 0; 0; 0; 0; 0];
u0 = [1;1;0.1;0.1];

%% ================= SIMULATION =================
Tsim = 7.5;
Nsim = round(Tsim/Ts);

Xlog = zeros(nx,Nsim);
Ulog = zeros(nu,Nsim);

P1log = zeros(2,Nsim);
P2log = zeros(2,Nsim);

%% ================= TIMING STORAGE =================
solveTime = zeros(Nsim,1);

%% ================= REFERENCE =================
t = (0:Nsim-1)*Ts;

[x_ref,y_ref,dx_ref,dy_ref,theta_ref,dtheta_ref] = getCircleTrajectory(Tsim,1,pi/2,Ts,pi/3);
xref_full = [x_ref;
             y_ref;
             theta_ref;
             dx_ref;
             dy_ref;
             dtheta_ref];

%% ================= PROFILE (optional) =================
profile on

%% ================= NMPC LOOP =================
for k = 1:Nsim

    Np = nlobj.PredictionHorizon;
    yref = zeros(Np,nx);

    for i = 1:Np
        idx = min(k+i-1,Nsim);
        yref(i,:) = xref_full(:,idx)';
    end

    %% ===== TIMER START =====
    tic;

    [u,~,~] = nlmpcmove(nlobj,x,u0,yref);

    solveTime(k) = toc;

    %% ===== SYSTEM UPDATE =====
    x = dynamicsDT(x,u,params,Ts);

    %% ===== LOGGING =====
    Xlog(:,k) = x;
    Ulog(:,k) = u;

    p1x = u(1);
    p2y = u(2);

    p1y = x(2) + h_body/2;
    p2x = x(1) + w_body/2;

    P1log(:,k) = [p1x; p1y];
    P2log(:,k) = [p2x; p2y];

    u0 = u;
    disp(k);
end

profile off

%% ================= PERFORMANCE METRICS =================
meanTime = mean(solveTime);
maxTime  = max(solveTime);
minTime  = min(solveTime);

disp('================ NMPC TIMING =================')
disp(['Mean solve time = ', num2str(meanTime*1000), ' ms'])
disp(['Max solve time  = ', num2str(maxTime*1000), ' ms'])
disp(['Min solve time  = ', num2str(minTime*1000), ' ms'])

disp('Real-time condition Ts:')
disp(Ts*1000)

if maxTime < Ts
    disp('✔ REAL-TIME FEASIBLE')
else
    disp('❌ NOT REAL-TIME')
end

%% ================= PLOTS =================

figure;
plot(solveTime*1000,'LineWidth',2);
grid on;
xlabel('Iteration');
ylabel('Solve time [ms]');
title('NMPC Solve Time per Step');

figure;
histogram(solveTime*1000);
xlabel('Solve time [ms]');
ylabel('Count');
title('Distribution of NMPC Solve Time');

figure;
plot(Xlog(1,:),Xlog(2,:),'b','LineWidth',2);
grid on; axis equal;
hold on;
plot(x_ref,y_ref,'r--','LineWidth',2);
legend('System','Reference');
title('Trajectory');



%% =====================================================
%% ============ CONSTRAINTS ============================
%% =====================================================
function cineq = contactConstraints(X,U,w,h)

cineq = [];

for k = 1:size(X,1)

    x = X(k,1);
    y = X(k,2);

    p1x = U(k,1);
    p2y = U(k,2);

    cineq = [cineq;
        p1x - (x + w/2);
        (x - w/2) - p1x;
        p2y - (y + h/2);
        (y - h/2) - p2y];
end

end