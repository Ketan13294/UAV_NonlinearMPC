function params = Parameters()
    % Parameters for the Crazyflie 2.1+
    %
    % Input args:
    % N/A
    %
    % Output args:
    % N/A

    % Time step
    params.Ts = 0.02;
    % Horizon
    params.N = 40;
    % State vector size
    params.nx = 18;
    % Input Vector size
    params.nu = 4;
    % Input Bounds
    params.fmin = 0;
    params.fmax = 20;

    % Arm Length [m]
    params.d = 0.315;
    % Mass of the quadrotor [Kg]
    params.m = 4.34;
    % gravity vector
    params.g = 9.81;
    % Moment of Inertia [kgm^2]
    params.I = diag([0.082, 0.0845, 0.1377]);
    % Inverse of Moment of Inertia [kgm^2]
    params.invI = inv(params.I);
    % Torque thrust ratio
    params.c_tau_f = 0.0008004;
    % Scene
    params.scene="fig8";

    % X unit axes
    params.e1 = [1;0;0];
    % Y unit axes
    params.e2 = [0;1;0];
    % Z unit axes
    params.e3 = [0;0;1];

    % Allocation matrix
    params.Aall = [  1      1      1      1 ;
              0     -params.d      0      params.d ;
              params.d      0     -params.d      0 ;
            -params.c_tau_f params.c_tau_f -params.c_tau_f params.c_tau_f ];

    % MPC Gains
    % Position
    params.Qp = diag([121, 121, 121]);
    % Velocity
    params.Qv = diag([20, 20, 20]);
    % Body rates
    params.Qw = diag([5, 5, 5]);
    % Attitude (via log map penalty)
    params.QR = 64.0;
    % Input effort
    params.R_u = 5e-2*eye(4);
    % Input rate change
    params.R_du = 5e-2*eye(4);

    % Terminal Cost
    % Position
    params.QpT = 20*params.Qp;
    % Velocity
    params.QvT = 20*params.Qv;
    % Body rates
    params.QwT = 20*params.Qw;
    % Attitude (via log map penalty)
    params.QRT = 20*params.QR;

end

% function params = Parameters()
%     % Parameters for the Crazyflie 2.1+
%     %
%     % Input args:
%     % N/A
%     %
%     % Output args:
%     % N/A
% 
%     % Time step
%     params.Ts = 0.02;
%     % Horizon
%     params.N = 40;
%     % State vector size
%     params.nx = 18;
%     % Input Vector size
%     params.nu = 6;
%     % Input Bounds
%     params.fmin = 0;
%     params.fmax = 6.125;
% 
%     % Arm Length [m]
%     params.d = 0.275;
%     % Mass of the quadrotor [Kg]
%     params.m = 1.535;
%     % gravity vector
%     params.g = 9.81;
%     % Moment of Inertia [kgm^2]
%     params.I = diag([0.0411, 0.0478, 0.0599]);
%     % Inverse of Moment of Inertia [kgm^2]
%     params.invI = inv(params.I);
%     % Torque thrust ratio
%     params.c_tau_f = 0.1;
% 
%     % X unit axes
%     params.e1 = [1;0;0];
%     % Y unit axes
%     params.e2 = [0;1;0];
%     % Z unit axes
%     params.e3 = [0;0;1];
% 
%     % Allocation matrix
%     params.Aall = [  1, 1, 1, 1, 1, 1 ;
%               0, -sqrt(3)*0.5*params.d, -sqrt(3)*0.5*params.d, 0, sqrt(3)*0.5*params.d sqrt(3)*0.5*params.d ;
%               params.d, params.d/2, -params.d/2, -params.d, -params.d/2, params.d/2;
%             -params.c_tau_f, params.c_tau_f, -params.c_tau_f, params.c_tau_f, -params.c_tau_f, params.c_tau_f ];
% 
%     % MPC Gains
%     % Position
%     params.Qp = diag([64, 64, 81]);
%     % Velocity
%     params.Qv = diag([16, 16, 18]);
%     % Body rates
%     params.Qw = diag([5, 5, 5]);
%     % Attitude (via log map penalty)
%     params.QR = 1.0;
%     % Input effort
%     params.R_u = 1e-2*eye(params.nu);
%     % Input rate change
%     params.R_du = 1e-2*eye(params.nu);
% 
%     % Terminal Cost
%     % Position
%     params.QpT = 20*params.Qp;
%     % Velocity
%     params.QvT = 20*params.Qv;
%     % Body rates
%     params.QwT = 20*params.Qw;
%     % Attitude (via log map penalty)
%     params.QRT = 20*params.QR;
% 
% end

% function params = Parameters()
% % Parameters for the Crazyflie 2.1+
% %
% % Input args:
% % N/A
% %
% % Output args:
% % N/A
% 
% % Arm Length [m]
% params.arm_length = 0.08;
% % Mass of the quadrotor [Kg]
% params.mass = 0.029;
% % Moment of Inertia [kgm^2]
% params.Inertia = [0.000023951,0,0;0,0.000023951,0;0,0,0.000032347];
% % Moment Constant [Nms^2]
% params.Km = 0.000018580;
% % Torque Constant [Ns^2]
% params.Kf = 0.005022;
% % Force Moment Constant
% params.cf = params.Km/params.Kf;
% % gravity vector
% params.g = [0,0,9.81];
% 
% % X unit axes
% params.e1 = [1;0;0];
% % Y unit axes
% params.e2 = [0;1;0];
% % Z unit axes
% params.e3 = [0;0;1];
% 
% end