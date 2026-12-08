function linearSimulator

    [P, X0] = initAircraft();

    % Initialize at trimmed flight
    Vtrim = 15;
    [Xtrim, Utrim] = trimAircraft(Vtrim,P);

    % Linearize about trim conditions
    [A, B] = linearizeAircraft(Xtrim,Utrim,P);

    % Initialize absolute states and inputs
    X = Xtrim;
    U = Utrim;

    % Initialize deviation vectors
    dX = zeros(size(Xtrim));
    dU = zeros(size(Utrim));

    % Simulation settings
    dt = 0.005;      % Physics time step: 200 Hz
    frameDt = 1/60;  % Target rendering rate: 60 Hz

    elevatorLimit = deg2rad(10);

    t = 0;
    accumulator = 0;

    % Keyboard states
    keys.up = false;
    keys.down = false;
    keys.w = false;
    keys.s = false;

    running = true;

    % Aircraft geometry
    body = 3*[-0.8 -0.7 -0.8 -0.6 -0.4 0.7 0.9 0.7 -0.8;
               0.0  0.1  0.4  0.4  0.1 0.1 0.0 -0.1 0.0];

    wing = 3*[-0.3 0.4 0.2 -0.3;
              -0.1 -0.1 -0.18 -0.1];

    % Create simulator window
    fig = figure('Name','Linear Aircraft Simulator', ...
        'WindowKeyPressFcn',@keyPress, ...
        'WindowKeyReleaseFcn',@keyRelease);

    hold on
    grid on
    axis equal

    xlabel('Horizontal Position [m]')
    ylabel('Altitude [m]')

    aircraftBody = patch(body(1,:),body(2,:),'b');
    aircraftWing = patch(wing(1,:),wing(2,:),'k');

    trail = animatedline('Color',[0.5 0.5 0.5], ...
        'MaximumNumPoints',2000);

    yline(0,'k','LineWidth',2);

    clock = tic;


    %% Main simulation loop

    while running && isgraphics(fig)

        elapsed = toc(clock);
        clock = tic;

        accumulator = accumulator + min(elapsed,0.1);

        % Advance physics
        while accumulator >= dt

            % Convert absolute inputs into input deviations
            dU = U - Utrim;

            % Integrate linear aircraft dynamics
            dX = linear_rk4Step(dX,dU,A,B,dt);

            % Advance simulation time
            t = t + dt;
            accumulator = accumulator - dt;

            % Reconstruct absolute aircraft states
            X = Xtrim + dX;

            % Account for nominal forward motion
            X(1) = X(1) + Vtrim*t;

            % Ground collision
            if X(2) <= 0
                X(2) = 0;
                running = false;
                break
            end

        end

        % Extract absolute states
        x = X(1);
        h = X(2);
        theta = X(5);

        V = hypot(X(3),X(4));
        gamma = atan2(X(4),X(3));
        alpha = theta-gamma;

        % Rotation matrix
        R = [cos(theta), -sin(theta);
             sin(theta),  cos(theta)];

        % Transform geometry
        bodyGlobal = R*body + [x;h];
        wingGlobal = R*wing + [x;h];

        % Update graphics
        set(aircraftBody,'XData',bodyGlobal(1,:), ...
            'YData',bodyGlobal(2,:));

        set(aircraftWing,'XData',wingGlobal(1,:), ...
            'YData',wingGlobal(2,:));

        addpoints(trail,x,h);

        xlim([x-25,x+25])
        ylim([h-15,h+15])

        % Aerodynamic diagnostics (display only)
        [L, D, M] = aerodynamics(V,alpha,X(6),U(2),P);
        T = P.Tmax * U(1);

        title(sprintf([ ...
            'Time: %.1f s | Speed: %.1f m/s | Alt: %.1f m\n' ...
            'Pitch: %.1f deg | AoA: %.1f deg\n' ...
            'Throttle: %.1f%% | Elevator: %.1f deg\n' ...
            'Thrust: %.1f N | Drag: %.1f N | Lift: %.1f N\n' ...
            'Keys: W=%d S=%d UP=%d DOWN=%d'], ...
            t, V, h, rad2deg(theta), rad2deg(alpha), ...
            100*U(1), rad2deg(U(2)), T, D, L, ...
            keys.w, keys.s, keys.up, keys.down));

        drawnow

        pause(max(0,frameDt-toc(clock)))

    end

    if isgraphics(fig) && X(2) <= 0
        title('Ground collision - simulation ended')
    end


    %% Keyboard callback functions

    function keyPress(~,event)

        switch event.Key

            case 'uparrow'
                U(2) = max(-elevatorLimit,U(2)-deg2rad(0.5));
                keys.up = true;

            case 'downarrow'
                U(2) = min(elevatorLimit,U(2)+deg2rad(0.5));
                keys.down = true;

            case 'c'
                U(2) = Utrim(2);

            case 'w'
                U(1) = min(1,U(1)+0.025);
                keys.w = true;

            case 's'
                U(1) = max(0,U(1)-0.025);
                keys.s = true;

            case 'r'
                X = Xtrim;
                U = Utrim;

                dX = zeros(size(Xtrim));
                dU = zeros(size(Utrim));

                t = 0;
                accumulator = 0;

                clearpoints(trail);

                keys.up = false;
                keys.down = false;
                keys.w = false;
                keys.s = false;

            case 'escape'
                running = false;

            case 'space'
                U(1) = 0;

        end

    end


    function keyRelease(~,event)

        switch event.Key

            case 'uparrow'
                keys.up = false;

            case 'downarrow'
                keys.down = false;

            case 'w'
                keys.w = false;

            case 's'
                keys.s = false;

        end

    end

end