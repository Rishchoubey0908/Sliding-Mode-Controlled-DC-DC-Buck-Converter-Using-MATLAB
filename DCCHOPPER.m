clc; clear; close all;

%% Initial Conditions
i0 = 0.1;
v0 = 5;
x0 = [i0; v0];

%% Simulation Time
tspan = [0 0.05];

%% Solve ODE
[t,x] = ode45(@buck_smc, tspan, x0);

%% Extract States
i = x(:,1);
v = x(:,2);

%% Desired Values
vd = 10;
R  = 30;
id = vd/R;

%% Plot Results
figure;

subplot(2,1,1)
plot(t,i,'LineWidth',1.5); hold on;
yline(id,'r--','LineWidth',1.2);
grid on;
xlabel('Time (s)')
ylabel('Inductor Current (A)')
title('Inductor Current Tracking')
legend('i(t)','i_d')

subplot(2,1,2)
plot(t,v,'LineWidth',1.5); hold on;
yline(vd,'r--','LineWidth',1.2);
grid on;
xlabel('Time (s)')
ylabel('Output Voltage (V)')
title('Output Voltage Regulation')
legend('v(t)','v_d')

%% -------- Sliding Mode Controller Function --------
function dx = buck_smc(~, x)

%% Parameters
L   = 20e-3;
C   = 20e-6;
R   = 30;
Vin = 15;

%% Desired Values
vd  = 10;
id  = vd/R;

%% States
i = x(1);
v = x(2);

%% Sliding Surface
lambda = 5;
sigma = (i - id) + lambda*(v - vd);

%% Smooth Switching Control
u = 0.5*(1 - tanh(100*sigma));

%% System Dynamics
di = (-v + u*Vin)/L;
dv = (i - v/R)/C;

%% State Vector
dx = [di; dv];
end