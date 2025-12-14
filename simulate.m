function [log_x,log_ref,log_u] = simulate(Tsim,params)
    N = params.N;
    Ts = params.Ts;
    nu = params.nu;
    m = params.m;
    g = params.g;

    % Initial state
    R0 = eye(3);
    x_init = [ zeros(3,1); zeros(3,1); reshape(R0,9,1); zeros(3,1) ];
    Ksim = round(Tsim/Ts);
    
    % Logging vector variables
    log_x = zeros(numel(x_init), Ksim+1);
    log_u = zeros(nu, Ksim);
    log_ref = zeros(18, Ksim+1);
    log_x(:,1) = x_init;
    
    % Logistics variables
    t_now = 0;
    u_last = (m*g/4)*ones(nu,1);  % trim hover guess

    [opti,X,U,x0,xref,vref,Rref,wref] =  OptiProblemSetup(params);
    %% Simulation
    for k = 1:Ksim
        % Build references over horizon
        % Figure 8  Reference
        [Pref, Vref, Rdes, Wdes] = refs_figure8(Ts, N, t_now, 2.0, 1.0, 1.5717,params.scene);
        log_ref(:,k) = [Pref(:,1); Vref(:,1); Rdes(:,1); Wdes(:,1)];
    
        % Set parameters
        opti.set_value(x0,   log_x(:,k));
        opti.set_value(xref, Pref);
        opti.set_value(vref, Vref);
        opti.set_value(Rref, Rdes);
        opti.set_value(wref, Wdes);
    
        % Warm start
        if k==1
            Xws = repmat(log_x(:,k),1,N+1);
            Uws = repmat(u_last,1,N);
        else
            Xws = [log_x(:,k), repmat(log_x(:,k),1,N)];
            Uws = [log_u(:,max(1,k-1)), repmat(log_u(:,max(1,k-1)),1,N-1)];
        end
        opti.set_initial(X, Xws);
        opti.set_initial(U, Uws);
    
        % Solve
        sol = opti.solve();
        Uopt = sol.value(U);
        Xopt = sol.value(X);
    
        uk = Uopt(:,1);
        log_u(:,k) = uk;
    
        % Apply to plant (same discrete model)
        xnext = full( NonLinDynamics( log_x(:,k), uk, params ) );
        log_x(:,k+1) = xnext;
    
        % Prepare next iter
        u_last = uk;
        t_now = t_now + Ts;
    
        % Warm start with previous optimal
        opti.set_initial(X, Xopt); opti.set_initial(U, Uopt);
    end
    
    % store last ref
    [Pref,Vref,Rdes,Wdes] = refs_figure8(Ts, N, t_now, 2.0, 1.0, 1.5717,params.scene);  
    log_ref(:,Ksim+1) = [Pref(:,1);Vref(:,1); Rdes(:,1); Wdes(:,1)];
end 
