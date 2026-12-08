function Xdot = aircraftDynamics(X, U, P)

    % Extract state variables
    x     = X(1);
    h     = X(2);
    vx    = X(3);
    vh    = X(4);
    theta = X(5);
    q     = X(6);

    % Extract control inputs
    throttle = U(1);
    deltaE   = U(2);

    % Calculate flight conditions
    V = sqrt(vx^2 + vh^2);
    gamma = atan2(vh, vx);
    alpha = atan2(sin(theta-gamma), cos(theta-gamma));
    % Propulsion
    T = P.Tmax * throttle;

    % Aerodynamic forces and moment
    [L, D, M] = aerodynamics(V, alpha, q, deltaE, P);

    % Sum forces
    Fx = T*cos(theta) - D*cos(gamma) - L*sin(gamma);

    Fh = T*sin(theta) - D*sin(gamma) + L*cos(gamma) - P.m*P.g;

    % Calculate accelerations
    ax = Fx / P.m;
    ah = Fh / P.m;
    qdot = M / P.Iyy;

    % State derivatives
    Xdot = [vx;
            vh;
            ax;
            ah;
            q;
            qdot];

end