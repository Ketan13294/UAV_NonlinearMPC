function [] = animate(traj,trajd,input_traj,params)
% real-time
real_time = true;
filename = './demo.gif'; % output file name
%% **************************** FIGURES *****************************
disp('Initializing figures...');
h_fig = gcf;
h_3d = gca;
view(3)
axis equal
grid on
xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]')
quadcolors = lines(1);

%% *********************** INITIAL CONDITIONS ***********************
disp('Setting initial conditions...');
% this determines the time step at which the solution is given
tstep    = 0.02;
% Total time
Tsim     = tstep*length(traj);
% image capture time interval
cstep    = 0.02;
% Steps to capture in figure
nstep    = cstep/tstep;
% Current time
time     = 0;
% runtime errors
err      = []; 
max_iter = round((Tsim-cstep)/cstep);

% Get start and stop position
x0        = traj(1,:);

xtraj     = zeros(max_iter*nstep, length(x0));
ttraj     = zeros(max_iter*nstep, 1);

x         = x0;          % state
input     = input_traj(1,:); % input
%% ************************* RUN SIMULATION *************************
disp('Simulation Running....');
for iter = 1:max_iter
    timeint = time:tstep:time+cstep;
    index = round(time/tstep)+1;
    tic;

    % Initialize quad plot
    if iter == 1
        QP = QuadPlot(1, x0, params.d, 1.0, quadcolors(1,:), 10, h_3d);
        desired_state = trajd(index,:);
        QP.UpdateQuadPlot(x, desired_state, input, time);
        h_title = title(sprintf('iteration: %d, time: %4.2f', iter, time));
    end

    % Run simulation
    tsave = timeint;
    xsave = traj(1+round(timeint/tstep),:);
    x     = xsave(end,:);
    input = input_traj(index,:);

    % Save to traj
    xtraj((iter-1)*nstep+1:iter*nstep,:) = xsave(1:end-1,:);
    ttraj((iter-1)*nstep+1:iter*nstep) = tsave(1:end-1);

    % Update quad plot
    desired_state = trajd(round((time + cstep)/tstep)+1,:);
    QP.UpdateQuadPlot(x, desired_state, input, time + cstep);
    set(h_title, 'String', sprintf('iteration: %d, time: %4.2f', iter, time + cstep))

    time = time + cstep; % Update simulation time
    t = toc;

    % Pause to make real-time
    if real_time && (t < cstep)
        pause(tstep*nstep);
    end

    frame = getframe(gcf);
    im = frame2im(frame);
    [imind, cm] = rgb2ind(im, 256);
    if iter == 1
        imwrite(imind, cm, filename, 'gif', 'Loopcount', inf, 'DelayTime', 0.1);
    else
        imwrite(imind, cm, filename, 'gif', 'WriteMode', 'append', 'DelayTime', 0.1);
    end
end

%% ************************* POST PROCESSING *************************
% Truncate xtraj and ttraj
xtraj = xtraj(1:iter*nstep,:);
ttraj = ttraj(1:iter*nstep);

% Truncate saved variables
QP.TruncateHist();

% Plot position
h_pos = figure('Name', ['Quad position']);
plot_state(h_pos, QP.state_hist(1:3,:), QP.time_hist, 'pos', 'vic');
plot_state(h_pos, QP.state_des_hist(1:3,:), QP.time_hist, 'pos', 'des');
plot_state(h_pos, QP.state_des_hist(1:3,:)-QP.state_hist(1:3,:), QP.time_hist, 'pos', 'err');
% Plot Orientation
h_pos = figure('Name', ['Quad Orientation']);
plot_state(h_pos, QP.state_hist(7:9,:), QP.time_hist, 'euler', 'vic');
plot_state(h_pos, QP.state_des_hist(7:9,:), QP.time_hist, 'euler', 'des');
plot_state(h_pos, QP.state_des_hist(7:9,:)-QP.state_hist(7:9,:), QP.time_hist, 'euler', 'err');
% Plot velocity
h_vel = figure('Name', ['Quad velocity']);
plot_state(h_vel, QP.state_hist(4:6,:), QP.time_hist, 'vel', 'vic');
plot_state(h_vel, QP.state_des_hist(4:6,:), QP.time_hist, 'vel', 'des');
plot_state(h_vel, QP.state_des_hist(4:6,:)-QP.state_hist(4:6,:), QP.time_hist, 'vel', 'err');
% Plot velocity
h_vel = figure('Name', ['Quad omega']);
plot_state(h_vel, QP.state_hist(10:12,:), QP.time_hist, 'omeg', 'vic');
plot_state(h_vel, QP.state_des_hist(10:12,:), QP.time_hist, 'omeg', 'des');
plot_state(h_vel, QP.state_des_hist(10:12,:)-QP.state_hist(10:12,:), QP.time_hist, 'omeg', 'err');

% Plot velocity
h_inp = figure('Name', ['Input']);
plot_state(h_inp, QP.input_hist, QP.time_hist, 'input', 'thru');


if(~isempty(err))
    error(err);
end

disp('finished.')

t_out = ttraj;
s_out = xtraj;

end