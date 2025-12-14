classdef HexPlot < handle
    %QUADPLOT Visualization class for hex

    properties (SetAccess = public)
        k = 0;
        qn;             % hex number
        time = 0;       % time
        state;          % state
        des_state;      % desried state [x; y; z; xdot; ydot; zdot];
        rot;            % rotation matrix body to world

        color;          % color of hex
        wingspan;       % wingspan
        height;         % height of hex
        motor;          % motor position

        state_hist        % position history
        state_des_hist;   % desired position history
        time_hist;      % time history
        max_iter;       % max iteration
    end

    properties (SetAccess = private)
        h_3d
        h_m14;  % motor 1 and 4 handle
        h_m25;  % motor 2 and 5 handle
        h_m36;  % motor 3 and 6 handle
        % h_m13;  % motor 1 and 3 handle
        % h_m24;  % motor 2 and 4 handle
        h_qz;   % z axis of hex handle
        h_qn;   % hex number handle
        h_pos_hist;     % position history handle
        h_pos_des_hist; % desired position history handle
        text_dist;  % distance of hex number to hex
    end

    methods
        % Constructor
        function Q = HexPlot(qn, state, wingspan, height, color, max_iter, h_3d)
            Q.qn = qn;
            Q.state = state;
            Q.wingspan = wingspan;
            Q.color = color;
            Q.height = height;
            Q.rot = reshape(Q.state(7:15),[3,3]);
            Q.motor = hex_pos(Q.state(1:3), Q.rot, Q.wingspan, Q.height);
            Q.text_dist = Q.wingspan / 3;
            Q.des_state = Q.state(1:6);

            Q.max_iter = max_iter;
            Q.state_hist = zeros(6, max_iter);
            Q.state_des_hist = zeros(6, max_iter);
            Q.time_hist = zeros(1, max_iter);

            % Initialize plot handle
            if nargin < 7, h_3d = gca; end
            Q.h_3d = h_3d;
            hold(Q.h_3d, 'on')
            Q.h_pos_hist = plot3(Q.h_3d, Q.state(1), Q.state(2), Q.state(3), 'r.');
            Q.h_pos_des_hist = plot3(Q.h_3d, Q.des_state(1), Q.des_state(2), Q.des_state(3), 'b.');
            Q.h_m14 = plot3(Q.h_3d, ...
                Q.motor(1,[1 4]), ...
                Q.motor(2,[1 4]), ...
                Q.motor(3,[1 4]), ...
                '-ko', 'MarkerFaceColor', Q.color, 'MarkerSize', 5);
            Q.h_m25 = plot3(Q.h_3d, ...
                Q.motor(1,[2 5]), ...
                Q.motor(2,[2 5]), ...
                Q.motor(3,[2 5]), ...
                '-ko', 'MarkerFaceColor', Q.color, 'MarkerSize', 5);
            Q.h_m36 = plot3(Q.h_3d, ...
                Q.motor(1,[3 6]), ...
                Q.motor(2,[3 6]), ...
                Q.motor(3,[3 6]), ...
                '-ko', 'MarkerFaceColor', Q.color, 'MarkerSize', 5);
            Q.h_qz = plot3(Q.h_3d, ...
                Q.motor(1,[7 8]), ...
                Q.motor(2,[7 8]), ...
                Q.motor(3,[7 8]), ...
                'Color', Q.color, 'LineWidth', 2);
            Q.h_qn = text(...
                Q.motor(1,7) + Q.text_dist, ...
                Q.motor(2,7) + Q.text_dist, ...
                Q.motor(3,7) + Q.text_dist, num2str(qn));
            hold(Q.h_3d, 'off')
        end

        % Update hex state
        function UpdateHexState(Q, state, time)
            Q.state = state;
            Q.time = time;
            Q.rot = reshape(Q.state(7:15),[3,3]); % Q.rot needs to be body-to-world
        end

        % Update desired hex state
        function UpdateDesiredHexState(Q, des_state)
            Q.des_state = des_state;
        end

        % Update hex history
        function UpdateHexHist(Q)
            Q.k = Q.k + 1;
            Q.time_hist(Q.k) = Q.time;
            Q.state_hist(:,Q.k) = Q.state(1:6);
            Q.state_des_hist(:,Q.k) = Q.des_state(1:6);
        end

        % Update motor position
        function UpdateMotorPos(Q)
            Q.motor = hex_pos(Q.state(1:3), Q.rot, Q.wingspan, Q.height);
        end

        % Truncate history
        function TruncateHist(Q)
            Q.time_hist = Q.time_hist(1:Q.k);
            Q.state_hist = Q.state_hist(:, 1:Q.k);
            Q.state_des_hist = Q.state_des_hist(:, 1:Q.k);
        end

        % Update hex plot
        function UpdateHexPlot(Q, state, des_state, time)
            Q.UpdateHexState(state, time);
            Q.UpdateDesiredHexState(des_state);
            Q.UpdateHexHist();
            Q.UpdateMotorPos();
            set(Q.h_m14, ...
                'XData', Q.motor(1,[1 4]), ...
                'YData', Q.motor(2,[1 4]), ...
                'ZData', Q.motor(3,[1 4]));
            set(Q.h_m25, ...
                'XData', Q.motor(1,[2 5]), ...
                'YData', Q.motor(2,[2 5]), ...
                'ZData', Q.motor(3,[2 5]));
            set(Q.h_m36, ...
                'XData', Q.motor(1,[3 6]), ...
                'YData', Q.motor(2,[3 6]), ...
                'ZData', Q.motor(3,[3 6]));
            set(Q.h_qz, ...
                'XData', Q.motor(1,[7 8]), ...
                'YData', Q.motor(2,[7 8]), ...
                'ZData', Q.motor(3,[7 8]))
            set(Q.h_qn, 'Position', ...
                [Q.motor(1,7) + Q.text_dist, ...
                Q.motor(2,7) + Q.text_dist, ...
                Q.motor(3,7) + Q.text_dist]);
            set(Q.h_pos_hist, ...
                'XData', Q.state_hist(1,1:Q.k), ...
                'YData', Q.state_hist(2,1:Q.k), ...
                'ZData', Q.state_hist(3,1:Q.k));
            set(Q.h_pos_des_hist, ...
                'XData', Q.state_des_hist(1,1:Q.k), ...
                'YData', Q.state_des_hist(2,1:Q.k), ...
                'ZData', Q.state_des_hist(3,1:Q.k));
            drawnow;
        end
    end

end