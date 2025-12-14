function [xnext] = NonLinDynamics(x,u,params)
    Ts   = params.Ts;
    m    = params.m;
    g    = params.g;
    e3   = params.e3;
    I    = params.I;
    invI = params.invI;
    Aall = params.Aall;
    
    % One-step discrete dynamics on (p,v,R,omega). CasADi-friendly.
    import casadi.*
    p    = x(1:3);
    v    = x(4:6);
    R    = reshape(x(7:15),3,3);
    w    = x(16:18);
    
    f = sum(u);                         % Total thrust
    M = Aall(2:4,:)*u;                  % Moments due to thrusts [M1;M2;M3]

    % dynamics (continuous)
    p_dot = v;
    v_dot = (f/m)*(R*e3) - [0;0;g];
    w_dot = invI*(M - hatm(w)*(I*w));   % use hat operator instead of cross()

    % Lie-group step for attitude
    Re = so3exp(w, Ts);
    R_next = R*Re;

    % Euler step on (p,v,w)
    p_next = p + Ts*p_dot;
    v_next = v + Ts*v_dot;
    w_next = w + Ts*w_dot;

    xnext = [p_next; v_next; reshape(R_next,9,1); w_next];

end