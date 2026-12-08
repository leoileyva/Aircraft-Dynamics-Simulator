function Xnext = rk4Step(X, U, P, dt)

    k1 = aircraftDynamics(X, U, P);

    k2 = aircraftDynamics(X + dt/2*k1, U, P);

    k3 = aircraftDynamics(X + dt/2*k2, U, P);

    k4 = aircraftDynamics(X + dt*k3, U, P);

    Xnext = X + dt/6*(k1 + 2*k2 + 2*k3 + k4);

end