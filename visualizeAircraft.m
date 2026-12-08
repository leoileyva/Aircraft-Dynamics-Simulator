function visualizeAircraft(t, X)

    % Aircraft geometry in local coordinates
    % Row 1: horizontal coordinates
    % Row 2: vertical coordinates

    body = [-0.8 -0.7 -0.8 -0.6 -0.4 0.7 0.9 0.7 -0.8;
             0.0  0.1  0.4  0.4  0.1 0.1 0.0 -0.1 0.0];

    wing = [-0.3 0.4 0.2 -0.3;
            -0.1 -0.1 -0.18 -0.1];

    % Visualization scaling
    scale = 3;

    body = scale * body;
    wing = scale * wing;

    % Create figure
    figure
    hold on
    grid on
    axis equal

    xlabel('Horizontal Position [m]')
    ylabel('Altitude [m]')

    % Initialize graphical objects
    aircraftBody = patch(body(1,:), body(2,:), 'b');
    aircraftWing = patch(wing(1,:), wing(2,:), 'k');

    trail = animatedline('Color', [0.5 0.5 0.5]);

    % Interpolate onto a uniform time grid
    dt = 1/60;
    tAnim = t(1):dt:t(end);
    XAnim = interp1(t, X, tAnim);

    % Animation loop
    for i = 1:length(tAnim)

        x = XAnim(i,1);
        h = XAnim(i,2);
        theta = XAnim(i,5);

        % Rotation matrix
        R = [cos(theta), -sin(theta);
             sin(theta),  cos(theta)];

        % Rotate and translate geometry
        bodyGlobal = R * body + [x; h];
        wingGlobal = R * wing + [x; h];

        % Update aircraft
        set(aircraftBody, ...
            'XData', bodyGlobal(1,:), ...
            'YData', bodyGlobal(2,:));

        set(aircraftWing, ...
            'XData', wingGlobal(1,:), ...
            'YData', wingGlobal(2,:));

        % Update flight trail
        addpoints(trail, x, h);

        % Camera follows aircraft
        xlim([x-25, x+25])
        ylim([h-15, h+15])

        title(sprintf('Time: %.2f s | Pitch: %.2f deg', ...
            tAnim(i), rad2deg(theta)))

        drawnow
        pause(dt)

    end

end