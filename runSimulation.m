clear;
clc;
close all;

% Initialize aircraft
[P, X0] = initAircraft();

% Simulation time interval [s]
tspan = [0 20];

% Constant control inputs
throttle = 0.5;
deltaE = deg2rad(0);

% Find steady level flight conditions
[X0, U] = trimAircraft(15, P);
X0(5) = X0(5) + deg2rad(1);

% Solve equations of motion
[t, X] = ode45(@(t,X) aircraftDynamics(X,U,P), ...
               tspan, X0);

% Extract states
x     = X(:,1);
h     = X(:,2);
vx    = X(:,3);
vh    = X(:,4);
theta = X(:,5);
q     = X(:,6);

% Calculate additional flight variables
V = sqrt(vx.^2 + vh.^2);
gamma = atan2(vh,vx);
alpha = theta - gamma;

%% Plot simulation results

figure

subplot(3,2,1)
plot(x,h)
xlabel('Horizontal Position [m]')
ylabel('Altitude [m]')
title('Flight Trajectory')
grid on

subplot(3,2,2)
plot(t,V)
xlabel('Time [s]')
ylabel('Airspeed [m/s]')
title('Airspeed')
grid on

subplot(3,2,3)
plot(t,rad2deg(theta))
xlabel('Time [s]')
ylabel('Pitch Angle [deg]')
title('Pitch Angle')
grid on

subplot(3,2,4)
plot(t,rad2deg(q))
xlabel('Time [s]')
ylabel('Pitch Rate [deg/s]')
title('Pitch Rate')
grid on

subplot(3,2,5)
plot(t,rad2deg(alpha))
xlabel('Time [s]')
ylabel('Angle of Attack [deg]')
title('Angle of Attack')
grid on

subplot(3,2,6)
plot(t,rad2deg(gamma))
xlabel('Time [s]')
ylabel('Flight Path Angle [deg]')
title('Flight Path Angle')
grid on

sgtitle('Aircraft Flight Dynamics')

visualizeAircraft(t, X)