function [Xtrim, Utrim] = trimAircraft(Vtrim, P)

    % Initial guesses
    % [Pitch angle; throttle; elevator deflection]
    z0 = [deg2rad(3); 0.2; 0];

    % Initialize Newton-Raphson
    z = z0;
    R = trimResidual(z,Vtrim,P);
    iter = 0;
    h = 1e-6;

    while norm(R) > 0.001

        % Calculate numerical Jacobian
        J = zeros(3,3);

        for i = 1:3
            z_perturbed = z;
            z_perturbed(i) = z_perturbed(i) + h;

            J(:,i) = (trimResidual(z_perturbed,Vtrim,P) - R)/h;
        end

        % Newton-Raphson correction
        dz = -J\R;
        z = z + dz;

        % Recalculate residual
        R = trimResidual(z,Vtrim,P);

        iter = iter + 1;

        % Divergence safeguards
        if any(~isfinite(z)) || any(~isfinite(R))
            error('Nonfinite solution encountered');
        end

        if norm(R) > 1e6
            error('Solution diverging');
        end

        if iter >= 100 && norm(R) > 0.001
            error('Maximum iterations reached');
        end

    end

    % Trimmed state vector
    Xtrim = [0;
             50;
             Vtrim;
             0;
             z(1);
             0];

    % Trimmed control inputs
    Utrim = [z(2); z(3)];

end


function R = trimResidual(z_guess, Vtrim, P)

    % Construct candidate state vector
    X = [0; 50; Vtrim; 0; z_guess(1); 0];

    % Construct candidate input vector
    U = [z_guess(2); z_guess(3)];

    % Evaluate aircraft dynamics
    Xdot = aircraftDynamics(X,U,P);

    % Residual accelerations
    R = Xdot([3,4,6]);

end