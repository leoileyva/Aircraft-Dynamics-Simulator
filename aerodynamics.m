function [L, D, M] = aerodynamics(V, alpha, q, deltaE, P)

    % Dynamic pressure
    Q = 0.5 * P.rho * V^2;

    % Nondimensional pitch rate
    qhat = q * P.c / (2 * max(V, 0.1));

    % Aerodynamic coefficients
    CL = P.CL0 + P.CLalpha * alpha;   

    CD = P.CD0 + P.k * CL^2;

    Cm = P.Cm0 ...
       + P.Cmalpha * alpha ...
       + P.Cmq * qhat ...
       + P.CmdeltaE * deltaE;

    % Aerodynamic forces and moment
    L = Q * P.S * CL;
    D = Q * P.S * CD;
    M = Q * P.S * P.c * Cm;

end