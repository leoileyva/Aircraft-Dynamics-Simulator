function dXnext = linear_rk4Step(dX, dU, A, B, dt)

    k1 = linearAircraftDynamics(dX, dU, A, B);

    k2 = linearAircraftDynamics(dX + dt/2*k1, dU, A, B);

    k3 = linearAircraftDynamics(dX + dt/2*k2, dU, A, B);

    k4 = linearAircraftDynamics(dX + dt*k3, dU, A, B);

    dXnext = dX + dt/6*(k1 + 2*k2 + 2*k3 + k4);

end
