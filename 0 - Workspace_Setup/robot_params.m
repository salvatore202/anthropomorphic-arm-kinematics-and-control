function p = robot_params()
    %ROBOT_PARAMS Parametri del braccio antropomorfo a 3 gdl (convenzione DH
    % di Siciliano). Tabella DH:
    %  i | a_i | alpha_i | d_i | theta_i
    %  1 |  0  |  +90deg |  0  |   q1
    %  2 |  a2 |    0    |  0  |   q2
    %  3 |  a3 |    0    |  0  |   q3
    
    p.a2 = 0.5;      % [m]
    p.a3 = 0.5;      % [m]
    p.r  = 0.1;      % [m] raggio dei link cilindrici (non serve per la sola
                      %     cinematica, la teniamo per riuso nei punti successivi)
    p.m1 = 5; p.m2 = 5; p.m3 = 5;   % [kg]
    p.g0 = 9.81;
    
    p.Im = 0.0004; p.Bm = 0.0001; p.nr = 100;  % parametri motore 
    p.mpayload = 1;                                   % payload nominale 
end