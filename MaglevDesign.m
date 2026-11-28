%% Magnetic Levitation Control Design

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
hbar = 0.009; %meters
ibar = sqrt(m*g/alpha*(hbar.^2)); 

% Equilbrium output
ybar = gamma * (hbar - s0);

% Set initial conditions for simulation
h0 = hbar;
hdot0 = 0;

% Simulate to final time Tf
Tf = 0.5;
sim('maglevOpenLoop',Tf);

% Plot Results: Measurement in V
% figure(1);
% plot(y.Time,y.Data);
% grid on;
% ylabel('Output y, V');

%% Linearization
% FILL IN YOUR WORK BELOW
c1 = (2*alpha*ibar.^2)/(m*hbar.^3);
c2 = -(2*alpha*ibar)/(m*hbar.^2);
%dh'' = c1*dh - c2*di

%TODO: insert work from slides

%Transfer function- G(s) = (gamma * c2) / (s^2 - c1)
a = 46.7^2; b = 1.614*a;
s = tf('s');
% G = b/(a - s^2);
G = tf([-b], [1, 0, -a])


%% PID controller design

% step 1: make PD controller to address transient response

%TODO fill in work from slides
PM = deg2rad(45); 
wc = 63;
T = tan(PM) / wc

k = (wc.^2 + a)*cos(PM) / b
PD_Kp = -k
PD_Kd = -k*T

PD_C = tf([PD_Kd, PD_Kp], [1]);

PD_L = PD_C * G;
PD_T = feedback(PD_L, 1) %closed loop tf

%coeff match -> wn = 62/35 ; damping = 0.6
% -> Ts = 0.1
% But steady state error so add I
%%%%%%%%%%%%%%

p = -4/3;
tmp0 = b*k - a
tmp1 = b*k*T;


PID_Kp = PD_Kp + tmp1*p/b;
PID_Kd = PD_Kd + p/b;
PID_Ki = tmp0*p/b;
PID_C = tf([PID_Kd, PID_Kp, PID_Ki], [1, 0])


%%%%%

Kp = PID_Kp 
Ki = PID_Ki
Kd = PID_Kd


%% Pre-filter to shape reference
% FILL IN YOUR WORK BELOW
F = tf([Ki], [Kd, Kp, Ki]);

%% Stability Margins
% FILL IN YOUR WORK BELOW
PID_L = PID_C * G;
clear margin
figure(1)
clf
margin(PID_L)



%% Nonlinear Simulation
% FILL IN YOUR WORK BELOW: Add your controller to Simulink diagram and 
% generate plots for various reference commands.

% Set Simulation Parameters
NoiseVariance = 5e-5;          % Sensor noise variance, m^2
StepValue     = 1.43; %0.004*gamma    % Magnitude of step, V  
StepTime      =    5;           % Time when step input occurs, sec
h0 = s0;                        % Initial ball position, m
hdot0 = 0;                      % Initial ball velocity, m/s

% Select reference signal: Step Input
%  RefSignal=1 for  step input
%  RefSignal=2 for  squarewave input
%  RefSignal=3 for  staircase input
RefSignal = 1;          % Index used by Reference Selector block

% Simulate
Tf = 15;
sim('maglevClosedLoop',Tf);

% Plot Results: Measurement in V
figure(2);
clf

subplot(4,1,1)
plot(y.Time,y.Data);
grid on;
ylabel('Output y, V');


subplot(4,1,2)
plot(i.Time,i.Data);
grid on;
ylabel('Output i, A');

subplot(4,1,3)
plot(h.Time,h.Data);
grid on;
ylabel('Output h, m');


subplot(4,1,4)
plot(r.Time,r.Data);
grid on;
ylabel('reference r, V');
