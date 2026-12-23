function [A, B] = linearizeAircraft(Xtrim, Utrim, P)

    n = length(Xtrim);
    m = length(Utrim);

    A = zeros(n,n);
    B = zeros(n,m);

    epsilon = 1e-5;

    % Calculate A matrix
    for i = 1:n

        dX = zeros(n,1);
        dX(i) = epsilon;

        fplus = aircraftDynamics(Xtrim+dX, Utrim, P);
        fminus = aircraftDynamics(Xtrim-dX, Utrim, P);

        A(:,i) = (fplus-fminus)/(2*epsilon);    %central difference method 
        % spits out 6x1 matrix

    end

    % Calculate B matrix
    for i = 1:m

        dU = zeros(m,1);
        dU(i) = epsilon;

        fplus = aircraftDynamics(Xtrim, Utrim+dU, P);
        fminus = aircraftDynamics(Xtrim, Utrim-dU, P);

        B(:,i) = (fplus-fminus)/(2*epsilon);

    end

   

end