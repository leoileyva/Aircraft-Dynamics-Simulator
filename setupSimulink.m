% Add project folder to MATLAB's search path
root = fileparts(mfilename('fullpath'));
addpath(root);

% Initialize aircraft
P = initAircraft();

% Calculate trim conditions
[Xtrim, Utrim] = trimAircraft(15, P);

% Load continuous-time controller
load(fullfile(root, 'pitchController.mat'), 'C');

% Discretize controller at 200 Hz
Cz = c2d(C, 0.005, 'tustin');

% Extract difference equation coefficients
[b, a] = tfdata(Cz, 'v');
