function [T_03, pe, J_p, det_J] = get_kinematics(q, p)
% Geometric parameters (DH)
a2 = p.a2;
a3 = p.a3;

% Unpack joint variables from input vector q
q1 = q(1);
q2 = q(2);
q3 = q(3);

% Homogeneous transformation matrices
A_01 = [cos(q1),  0,  sin(q1), 0;
        sin(q1),  0, -cos(q1), 0;
              0,  1,        0, 0;
              0,  0,        0, 1];

A_12 = [cos(q2), -sin(q2), 0, a2*cos(q2);
        sin(q2),  cos(q2), 0, a2*sin(q2);
              0,        0, 1,          0;
              0,        0, 0,          1];

A_23 = [cos(q3), -sin(q3), 0, a3*cos(q3);
        sin(q3),  cos(q3), 0, a3*sin(q3);
              0,        0, 1,          0;
              0,        0, 0,          1];

% Total direct kinematics
T_03 = simplify(A_01 * A_12 * A_23);

% End-effector position vector
pe = T_03(1:3, 4);

% Position Jacobian calculation (3x3)
J_p = simplify(jacobian(pe, q));

% Determinant calculation and simplification
det_J = simplify(det(J_p));

end

