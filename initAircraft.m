%% Aircraft Parameters
function [P, X0] = initAircraft()
% Environmental parameters
P.g = 9.81;
P.rho = 1.225;

% Aircraft physical parameters
P.m = 2.0;       % Mass [kg]
P.Iyy = 0.15;    % Pitch inertia [kg*m^2]
P.S = 0.45;      % Wing area [m^2]
P.c = 0.25;      % Mean chord [m]

% Aerodynamic lift coefficients
P.CL0 = 0.2;
P.CLalpha = 5.5;

% Aerodynamic drag coefficients
P.CD0 = 0.025;
P.k = 0.06;

% Aerodynamic moment coefficients
P.Cm0 = 0.03;
P.Cmalpha = -0.8;
P.Cmq = -10;
P.CmdeltaE = -1.1;

% Propulsion
P.Tmax = 15;     % Maximum thrust [N]

% Initial conditions
x0 = 0;
h0 = 50;
vx0 = 15;
vh0 = 0;
theta0 = deg2rad(3);
q0 = 0;

% Initial state vector
X0 = [x0; h0; vx0; vh0; theta0; q0];
end