function K = hatm(w)
    % Skew-symmetric matrix from 3-vector, MX/SX safe
    z = w(1)*0;
    K = [   z,   -w(3),  w(2);
           w(3),  z,    -w(1);
          -w(2),  w(1),  z   ];
end