function Re = so3exp(omega, dt)
    % Smooth Rodrigues exp: differentiable at omega = 0, works for MX/SX and double
    import casadi.*

    if isnumeric(omega)
        % -------- Numeric branch (for plant rollout) ----------------------
        s2   = sum(omega.^2);
        eps2 = 1e-12;
        th   = sqrt(s2 + eps2) * dt;

        th2 = th*th; th4 = th2*th2;
        A_series = 1 - th2/6 + th4/120;      % ≈ sin(th)/th
        B_series = 0.5 - th2/24 + th4/720;   % ≈ (1-cos(th))/th^2
        th_switch = 1e-6;

        if th < th_switch
            A = A_series;  B = B_series;
        else
            A = sin(th)/th;
            B = (1 - cos(th))/(th2);
        end

        K = [    0,       -omega(3),  omega(2);
               omega(3),     0,      -omega(1);
              -omega(2),  omega(1),     0      ];
        Re = eye(3) + (A*dt)*K + (B*dt*dt)*(K*K);

    else
        % -------- CasADi symbolic branch (MX/SX) -------------------------
        s2   = dot(omega, omega);           % MX/SX-safe
        eps2 = 1e-12;
        th   = sqrt(s2 + eps2) * dt;

        z = omega(1)*0;                     % zero of matching type
        K = [   z,        -omega(3),  omega(2);
              omega(3),    z,        -omega(1);
             -omega(2),  omega(1),    z       ];

        th2 = th*th; th4 = th2*th2;
        A_series = 1 - th2/6 + th4/120;
        B_series = 0.5 - th2/24 + th4/720;
        A_exact  = sin(th)/th;
        B_exact  = (1 - cos(th))/(th2 + 0);
        th_switch = 1e-6;

        A = if_else(th < th_switch, A_series, A_exact);
        B = if_else(th < th_switch, B_series, B_exact);

        if isa(omega,'casadi.SX')
            I3 = SX.eye(3);
        else
            I3 = MX.eye(3);
        end
        Re = I3 + (A*dt)*K + (B*dt*dt)*(K*K);
    end
end