function dXdot = linearAircraftDynamics(dX, dU, A, B)

   dXdot = A*dX + B*dU;

end