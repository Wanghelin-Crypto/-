% Reproduce the numerical mass update using MATLAB + Control System Toolbox.
% Run in this directory: validate_mass_update
% This checks a fixed-length upright model, not ground contact/self-righting.
folder = fileparts(mfilename('fullpath'));
addpath(folder);
M1 = 16.85;
Q = diag([17 1 70 1 7000 20]);
Ru = diag([45 2]);
fit_lengths = 0.10:0.01:0.46;
gains = zeros(length(fit_lengths),12);
for i = 1:length(fit_lengths)
    [A,B] = chassis_linear_model(fit_lengths(i),M1);
    K = lqr(A,B,Q,Ru);
    gains(i,:) = reshape(K.',1,12);
end
coeffs = zeros(12,4);
for i = 1:12
    coeffs(i,:) = polyfit(fit_lengths,gains(:,i).',3);
end
stored = sscanf(strrep(fileread(fullfile(folder,'poly_coeff.txt')),',',' '),'%f');
stored = reshape(stored,4,12).';
assert(max(abs(coeffs(:)-stored(:))) <= 5.1e-7,'Stored coefficient mismatch');

% Optional direct cross-check against the original symbolic equations.
if license('test','Symbolic_Toolbox') && exist('sym','file')
    [Ks,As,Bs] = get_k_length(0.19,M1);
    [A,B] = chassis_linear_model(0.19,M1);
    assert(norm(A-As,'fro') < 1e-7 && norm(B-Bs,'fro') < 1e-7);
    assert(norm(lqr(A,B,Q,Ru)-Ks,'fro') < 1e-7);
end

lengths = linspace(0.10,0.46,721);
worst_pole = -inf; worst_radius = 0; worst_relative_error = 0;
worst_observer_pole = -inf; worst_observer_radius = 0;
c = single(stored);
for length_value = lengths
    [A,B] = chassis_linear_model(length_value,M1);
    K = lqr(A,B,Q,Ru);
    L = single(length_value);
    values = c(:,1).*L.*L.*L + c(:,2).*L.*L + c(:,3).*L + c(:,4);
    Kc = reshape(double(values),6,2).';
    worst_relative_error = max(worst_relative_error,norm(K-Kc,'fro')/norm(K,'fro'));
    worst_pole = max(worst_pole,max(real(eig(A-B*Kc))));
    Z = expm([A B; zeros(2,8)]*0.003);
    Ad = Z(1:6,1:6); Bd = Z(1:6,7:8);
    worst_radius = max(worst_radius,max(abs(eig(Ad-Bd*Kc))));
    % Sensitivity check assumes the existing observer encoder signs.
    % Model and observer both use the measured 0.0675 m radius.
    S = eye(6);
    S(3,1)=length_value; S(4,2)=length_value;
    for power = [0.6 0.8 1.0]
        Ko = Kc*diag([1 1 power 2.5*power 1 1])*S;
        worst_observer_pole=max(worst_observer_pole,max(real(eig(A-B*Ko))));
        worst_observer_radius=max(worst_observer_radius,max(abs(eig(Ad-Bd*Ko))));
    end
end
assert(worst_pole < 0 && worst_radius < 1);
assert(worst_observer_pole < 0 && worst_observer_radius < 1);
fprintf('M1=%.2f kg, Mg=%.3f N per leg\n',M1,M1*9.8/2);
fprintf('721 lengths: worst pole=%.6f, 3ms spectral radius=%.9f\n',worst_pole,worst_radius);
fprintf('Maximum relative gain-fit error=%.4f%%\n',100*worst_relative_error);
fprintf('Observer sensitivity: pole=%.6f, radius=%.9f\n',worst_observer_pole,worst_observer_radius);
