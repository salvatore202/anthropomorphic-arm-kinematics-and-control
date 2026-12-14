function [M, C, g] = robot_dynamics(q, dq, p, payload_mass)
% DYNAMIC MODEL FOR 3-DOF ANTHROPOMORPHIC MANIPULATOR
% Computes Inertia Matrix M(q), Coriolis Matrix C(q,dq), Gravity Vector g(q)

    if nargin < 4, payload_mass = p.mpayload; end % Nominal payload 1kg

    a2 = p.a2; a3 = p.a3; r = p.r;
    m1 = p.m1; m2 = p.m2; m3 = p.m3 + payload_mass; % Link 3 + Payload
    g0 = p.g0; Im = p.Im; nr = p.nr;

    q1 = q(1); q2 = q(2); q3 = q(3);
    dq1 = dq(1); dq2 = dq(2); dq3 = dq(3);

    c2 = cos(q2); s2 = sin(q2);
    c23 = cos(q2+q3); s23 = sin(q2+q3);
    s3 = sin(q3);

    % Centers of mass (CoM) distances along links
    lc2 = a2 / 2;
    lc3 = (p.m3 * (a3/2) + payload_mass * a3) / m3; % Shifted CoM due to payload

    % Link Inertia Tensors (Cylindrical approximation)
    I2_xx = 0.5*m2*r^2; I2_yy = (1/12)*m2*(3*r^2 + a2^2);
    I3_xx = 0.5*m3*r^2; I3_yy = (1/12)*m3*(3*r^2 + a3^2);

    % --- 1. INERTIA MATRIX M(q) ---
    M = zeros(3,3);
    % Motor Inertia contribution
    M_m = (nr^2 * Im) * eye(3);

    % Link mass & inertia terms
    m11 = I2_yy*s2^2 + I3_yy*s23^2 + m2*(lc2*c2)^2 + m3*(a2*c2 + lc3*c23)^2;
    m22 = I2_xx + m2*lc2^2 + I3_xx + m3*(a2^2 + lc3^2 + 2*a2*lc3*cos(q3));
    m23 = I3_xx + m3*(lc3^2 + a2*lc3*cos(q3));
    m33 = I3_xx + m3*lc3^2;

    M_l = [m11,   0,   0;
             0, m22, m23;
             0, m23, m33];

    M = M_l + M_m;

    % --- 2. CORIOLIS MATRIX C(q,dq) (Christoffel Symbols) ---
    C = zeros(3,3);
    % Derivatives of inertia matrix for Christoffel formulations
    dm11_dq2 = 2*I2_yy*s2*c2 + 2*I3_yy*s23*c23 - 2*m2*lc2^2*s2*c2 - 2*m3*(a2*c2+lc3*c23)*(a2*s2+lc3*s23);
    dm11_dq3 = 2*I3_yy*s23*c23 - 2*m3*(a2*c2+lc3*c23)*(lc3*s23);
    dm22_dq3 = -2*m3*a2*lc3*s3;
    dm23_dq3 = -m3*a2*lc3*s3;

    C(1,1) = 0.5 * (dm11_dq2*dq2 + dm11_dq3*dq3);
    C(1,2) = 0.5 * dm11_dq2 * dq1;
    C(1,3) = 0.5 * dm11_dq3 * dq1;
    
    C(2,1) = -C(1,2);
    C(2,2) = 0.5 * dm22_dq3 * dq3;
    C(2,3) = 0.5 * dm22_dq3 * (dq2 + dq3);

    C(3,1) = -C(1,3);
    C(3,2) = 0.5 * dm22_dq3 * dq2 - dm23_dq3 * dq2;
    C(3,3) = 0;

    % --- 3. GRAVITY VECTOR g(q) ---
    g = zeros(3,1);
    g(2) = m2 * g0 * lc2 * c2 + m3 * g0 * (a2*c2 + lc3*c23);
    g(3) = m3 * g0 * lc3 * c23;
end