function [P,V,Rd,Wd] = refs_figure8(Ts, N, t0, a, z0, yaw,~)
    % Gerono lemniscate position ref, level attitude, constant yaw
    t  = t0 + (0:N)*Ts;
    w  = 0.2*2*pi;
    x  = a * sin(w*t);
    y  = a * sin(w*t).*cos(w*t);
    z = z0/2*sin(2*w*t-pi/2)+z0;
    P  = [x; y; z];

    % Often we emphasize position tracking; set vref=0
    V = [a*w*cos(w*t);a*w*cos(2*w*t);z0*w*cos(2*w*t-pi/2)];

    % Attitude ref: keep yaw constant, level
    cy = cos(yaw); sy = sin(yaw);
    Rz = [cy -sy 0; sy cy 0; 0 0 1];
    Rd = repmat(reshape(Rz,9,1),[1,N+1]);
    
    % Angular Velocity
    Wd = zeros(3,N+1);
end