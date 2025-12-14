function [opti,X,U,x0,xref,vref,Rref,wref] = OptiProblemSetup(params)
    import casadi.*
    opti = casadi.Opti();               % Optimization problem
    
    % Parameters
    Ts   = params.Ts;                   % sample time (s)
    N    = params.N;                    % horizon length

    % Bounds
    f_min = params.fmin;  f_max = params.fmax;       % N per rotor (edit to your propulsors)

    % Decision vars
    nx   = params.nx;                     % Number of state variables [p(3); v(3); vec(R)(9); omega(3)]
    nu   = params.nu;                     % Number of Inputs [u1 u2 u3 u4]
    X    = opti.variable(nx, N+1);         % Symbolic State variables over N horizon
    U    = opti.variable(nu, N);           % Symbolic Input variables over N horizon
    
    % Parameters (updated online)
    x0   = opti.parameter(nx);          % initial state
    xref = opti.parameter(3, N+1);      % position references
    vref = opti.parameter(3, N+1);      % velocity refs (often zeros)
    Rref = opti.parameter(9, N+1);      % attitude refs (vec of 3x3)
    wref = opti.parameter(3, N+1);      % angular-vel refs (zeros)
    
    % ---- Cost weights --------------------------------------------------------
    Qp   = params.Qp;                     % position
    Qv   = params.Qv;                     % velocity
    Qw   = params.Qw;                     % body rates
    QR   = params.QR;                     % attitude (via log map penalty)
    R_u  = params.R_u;                   % input effort
    R_du = params.R_du;                 % input rate change

    QpT  = params.QpT;                     % position
    QvT  = params.QvT;                     % velocity
    QwT  = params.QwT;                     % body rates
    QRT  = params.QRT;                     % attitude (via log map penalty)
    
    % ---- Dynamics & input bounds ----------------
    for k = 1:N
        xk = X(:,k);    
        uk = U(:,k);
        xk1 = NonLinDynamics(xk, uk, params);
        opti.subject_to(X(:,k+1) == xk1);
    
        % Rotor bounds
        opti.subject_to(f_min <= uk <= f_max);
    end
    
    % ----- Initial condition ---------------------
    opti.subject_to(X(:,1) == x0);
    
    % ----- Objective: stage + terminal costs -----
    J = 0;
    
    for k = 1:N
        xk = X(:,k);
        uk = U(:,k);
    
        pk = xk(1:3);
        vk = xk(4:6);
        Rk = reshape(xk(7:15),3,3);
        wk = xk(16:18);
    
        % Tracking refs
        pdes = xref(:,k);
        vdes = vref(:,k);
        Rdes = reshape(Rref(:,k),3,3);
        wdes = wref(:,k);
    
        % Position/velocity errors
        J = J + (pk-pdes).' * Qp * (pk-pdes) + (vk-vdes).' * Qv * (vk-vdes);
    
        % Attitude error via small-angle log map approx: xi ≈ 0.5*vee(C - C')
        C  = Rdes' * Rk;
        xi = 0.5*[C(3,2)-C(2,3); C(1,3)-C(3,1); C(2,1)-C(1,2)];
        J  = J + QR * (xi.'*xi);
    
        % Body-rate penalty
        J = J + (wk-wdes).' * Qw * (wk-wdes);
    
        % Input effort
        J = J + uk.' * R_u * uk;
    
        % Input rate (Δu)
        if k>1
            duk = U(:,k) - U(:,k-1);
            J = J + duk.'*R_du*duk;
        end
    end
    
    % Terminal costs
    pN = X(1:3,N+1);
    vN = X(4:6,N+1);
    RN = reshape(X(7:15,N+1),3,3);
    wN = X(16:18,N+1);

    pNd = xref(:,N+1);
    vNd = vref(:,N+1);
    RNd = reshape(Rref(:,N+1),3,3);
    wNd = wref(:,N+1);

    C = RNd' * RN;
    xiN = 0.5*[C(3,2)-C(2,3); C(1,3)-C(3,1); C(2,1)-C(1,2)];

    J = J ...
      + (pN-pNd).'*QpT*(pN-pNd) ...
      + (vN-vNd).'*QvT*(vN-vNd) ...
      + (xiN.'*QRT*xiN) ...
      + (wN-wNd).'*QwT*(wN-wNd);
    
    opti.minimize(J);
    
    % ----- IPOPT options ------------------------
    p_opts = struct('expand',false);
    s_opts = struct('max_iter', 50, 'print_level', 0, ...
                    'tol', 1e-6, 'dual_inf_tol',1e-6, 'constr_viol_tol',1e-6);
    opti.solver('ipopt', p_opts, s_opts);
end