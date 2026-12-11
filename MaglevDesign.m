%% f
%% Magnetic Levitation Control Design
clear; close all; clc;

%% Model Parameters
m = 20e-3;                    % Mass, kg
g = 9.81;                       % Gravitational constant, m/s^2
alpha = 1.241578125e-3*m;       % Magnetic force constant, N*m^2/(A^2)

gamma = 143.48;                 % Sensor gain, V/m
s0 = 0.022;                     % Sensor offset, m

umin = -5;                      % Minimum input, A
umax = 5;                       % Maximum input, A

%% Equilbrium Point
% FILL IN YOUR WORK BELOW
% Equilibrium height, current, and output.

% Equilibrium height and current
hbar = 0.009;
ibar = sqrt(m*g*hbar^2/alpha);

% Equilbrium output
ybar = gamma*(hbar-s0);

% Set initial conditions for simulation
h0 = hbar;
hdot0 = 0;

% Simulate to final time Tf
Tf = 0.5;
sim('maglevOpenLoop',Tf);

% Plot Results: Measurement in V
figure(1);
plot(y.Time,y.Data);
grid on;
ylabel('Output y, V');
title('Verification of equilibrium');

%% Linearization
% FILL IN YOUR WORK BELOW
s = tf('s');

a = 2*alpha*ibar^2/(m*hbar^3);
b = -2*alpha*ibar/(m*hbar^2);

H = b/(s^2-a);
G = gamma*H;

%% PID controller design
% FILL IN YOUR WORK BELOW
pdes = [-1.4 -60 -60];
Ddes = poly(pdes);

B = -gamma*b;

Kd = -Ddes(2)/B;
Kp = -(Ddes(3)+a)/B;
Ki = -Ddes(4)/B;

tauD = 1e-3;   % derivative filter
K = Kp + Ki/s + Kd*s/(tauD*s + 1);

T1 = feedback(G*K,1);
U1 = feedback(K,G);

fprintf('Poles of T1: \n');
disp(pole(T1));
fprintf('T1 step info of magnitude 1.43: \n');
disp(stepinfo(1.43*T1));

t = 0:0.001:8;

figure;
step(1.43*T1,t);
grid on;
title('1-DOF Output Step Response');
ylabel('\delta y (V)');

%% Pre-filter to shape reference
% FILL IN YOUR WORK BELOW
F = tf(Ki,[Kd Kp Ki]);

T2 = minreal(F*T1);
U2 = minreal(F*U1);

figure;

subplot(2,1,1);
step(1.43*T1,1.43*T2,t);
grid on;
legend('1-DOF','2-DOF', 'Location', 'best');
ylabel('\delta y (V)');
title('Output Response Comparison');

subplot(2,1,2);
step(1.43*U1, 1.43*U2,t);
grid on;
legend('1-DOF','2-DOF', 'Location', 'best');
ylabel('\delta i (A)');
title('Control Current Comparison');
ylim([-10, inf]);   % avoid filtered 1-DOF very negative value

fprintf('T2 step info of magnitude 1.43: \n');
disp(stepinfo(1.43*T2));
fprintf('DC Gain of F: %g\n', dcgain(F));

%% Stability Margins
% FILL IN YOUR WORK BELOW
L = G*K;

figure;
margin(L);
grid on;
title('Open-Loop Stability Margins');

[Gm,Pm,Wcg,Wcp] = margin(L);

fprintf('Gain Margin: %.2f dB\n',20*log10(Gm));
fprintf('Phase Margin: %.2f degrees\n',Pm);
fprintf('Gain Crossover: %.2f rad/s\n',Wcp);

fprintf('L all margin info: \n');
disp(allmargin(L));
if isstable(T1)
    fprintf('T1 is stable\n');
else
    fprintf('T1 is not stable\n');
end

%% Nonlinear Simulation
% FILL IN YOUR WORK BELOW: Add your controller to Simulink diagram and 
% generate plots for various reference commands.
% Controller sample time
Ts = 0.001;

% Discretize reference pre-compensator
Fd = c2d(F,Ts,'zoh');
[Fdnum,Fdden] = tfdata(Fd,'v');

% Set Simulation Parameters
NoiseVariance = 5e-5;
StepTime = 5;

% Initial conditions
h0 = hbar;
hdot0 = 0;

% Reference signal selection
% 1 = Step
% 2 = Square wave
% 3 = Staircase
RefSignal = 1;

for factor = [0.004, 0.008, 0.016]
    StepValue = factor*gamma;

    % Simulation duration
    if RefSignal == 1
        Tf = 15;
    else
        Tf = 60;
    end

    % Run nonlinear simulation
    out = sim('maglevClosedLoop', ...
        'StopTime',num2str(Tf), ...
        'ReturnWorkspaceOutputs','on');

    % Extract simulation results
    y = out.y;
    i = out.i;
    r = out.r;
    h = out.h;
    rpos = out.rpos;

    % Convert reference to absolute voltage
    rabs = r.Data + ybar;

    % Calculate height without sensor noise
    htrue = y.Data/gamma + s0;

    % Plot nonlinear response
    figure;

    subplot(3,1,1);
    plot(y.Time,y.Data,'b','LineWidth',1.5);
    hold on;
    plot(r.Time,rabs,'r--','LineWidth',1.5);
    grid on;
    ylabel('Voltage (V)');
    legend('Output','Reference', 'Location', 'best');
    title(['Nonlinear Closed-Loop Response, ', ...
        sprintf('Step size: %g V\n', StepValue)]);

    subplot(3,1,2);
    plot(y.Time,htrue*1000,'b','LineWidth',1.5);
    hold on;
    plot(rpos.Time,rpos.Data*1000,'r--','LineWidth',1.5);
    grid on;
    ylabel('Height (mm)');
    legend('Output','Reference', 'Location', 'best');

    subplot(3,1,3);
    plot(i.Time,i.Data,'b','LineWidth',1.5);
    hold on;
    yline(umax,'r--');
    yline(0,'r--');
    grid on;
    ylabel('Current (A)');
    xlabel('Time (s)');
end

%% Generate Hardware Data File

[Fnum,Fden] = tfdata(F,'v');

save('LabData.mat','Ki','Kp','Kd','Fnum','Fden');


