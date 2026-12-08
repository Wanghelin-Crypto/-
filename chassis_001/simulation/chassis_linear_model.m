function [A, B] = chassis_linear_model(leg_length, M1)
% Upright linearization of the equations in get_k_length.m.
% State: [theta d_theta x d_x phi d_phi]. Input: [T Tp].
% M1 is used directly, following the original model's convention.
if nargin < 2
    M1 = 16.85;
end
validateattributes(leg_length, {'numeric'}, {'real','finite','scalar','positive'});
validateattributes(M1, {'numeric'}, {'real','finite','scalar','positive'});
R1 = 0.0675; mw1 = 0.566; mp1 = 1.258; l1 = 0.05;
L1 = leg_length / 2;
Iw1 = 0.5 * mw1 * R1^2;
Ip1 = mp1 * (leg_length^2 + 0.06^2) / 12;
IM1 = M1 * (0.14^2 + 0.35^2) / 12;
C = M1 * leg_length + mp1 * L1;
H = [Ip1+M1*leg_length^2+mp1*L1^2, C, -M1*l1*leg_length;
     C, M1+mp1+mw1+Iw1/R1^2, -M1*l1;
     -M1*l1*leg_length, -M1*l1, IM1+M1*l1^2];
G = diag([9.8*C, 0, M1*9.8*l1]);
U = [-1, 1; 1/R1, 0; 0, 1];
A = zeros(6); B = zeros(6,2);
A(1,2) = 1; A(3,4) = 1; A(5,6) = 1;
A([2,4,6],[1,3,5]) = H\G;
B([2,4,6],:) = H\U;
end
