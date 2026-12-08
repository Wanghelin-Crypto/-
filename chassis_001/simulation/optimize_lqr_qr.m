function result = optimize_lqr_qr(output_folder)
% Automatically tune diagonal Q/R for the chassis upright LQR.
%
% State:  [theta d_theta x d_x phi d_phi]
% Input:  [T Tp]
%
% IMPORTANT:
%   Replace cfg.u_max with the real continuous actuator limits before using
%   the result on hardware. The default values are only starting points.
%
% Run from this folder:
%   result = optimize_lqr_qr;
%   result = optimize_lqr_qr('path/to/output_folder');
%
% The optimizer uses the existing linear model and evaluates each candidate
% over several leg lengths, disturbances, the 3 ms sample period, and input
% saturation. It does not model ground contact or self-righting.

cfg.mass = 16.85;
cfg.lengths = [0.10 0.15 0.19 0.25 0.34 0.40 0.46];
cfg.Ts = 0.003;
cfg.sim_time = 4.0;
cfg.max_starts = 4;
cfg.max_iter = 160;

% State normalization used by the objective. These are allowable error
% scales, not LQR weights.
cfg.x_scale = [deg2rad(5) deg2rad(30) 0.03 0.30 deg2rad(5) deg2rad(30)].';

% Replace these with measured motor/virtual-joint limits.
cfg.u_max = [4.0 20.0].';

% Initial operating-point disturbances used for the comparison.
cfg.x0 = [ ...
    deg2rad(3)  0       0       0       0       0;
    0           0       0.02    0       0       0;
    0           0       0       0       deg2rad(3) 0;
    deg2rad(3)  0       0.02    0       deg2rad(3) 0;
    0           0       0       0       0       0.10];

q0 = [17 1 70 1 7000 20];
r0 = [45 2];
z0 = log([q0 r0]);
baseline_objective = objective(z0,cfg);

% Multiple starts reduce the chance of accepting a poor local minimum.
starts = [ ...
    z0;
    z0 + [log(3)  log(3)  log(0.5) log(0.5) log(3)  log(3)  log(2)  log(2)];
    z0 + [log(0.3) log(0.3) log(2)   log(2)   log(0.3) log(0.3) log(0.5) log(0.5)];
    z0 + [0 0 log(3) log(3) 0 0 log(2) log(2)]];

opts = optimset('Display','iter', ...
    'MaxIter',cfg.max_iter, 'MaxFunEvals',2500, ...
    'TolX',1e-3, 'TolFun',1e-3);

best.f = inf;
best.z = z0;
search_objective = inf(min(cfg.max_starts,size(starts,1)),1);
search_exitflag = zeros(size(search_objective));
for i = 1:min(cfg.max_starts,size(starts,1))
    fprintf('\n=== LQR Q/R start %d/%d ===\n', i, min(cfg.max_starts,size(starts,1)));
    [z, f, exitflag] = fminsearch(@(z)objective(z,cfg), starts(i,:), opts);
    search_objective(i) = f;
    search_exitflag(i) = exitflag;
    if f < best.f
        best.f = f;
        best.z = z;
    end
end

q = exp(best.z(1:6));
r = exp(best.z(7:8));
Q = diag(q);
R = diag(r);

[A_nom,B_nom] = chassis_linear_model(0.19,cfg.mass);
K_nom = lqr(A_nom,B_nom,Q,R);
metrics = evaluate(q,r,cfg);

% Fit the same cubic K(L) table used by the existing firmware workflow.
fit_lengths = linspace(0.10,0.46,37);
gain_table = zeros(numel(fit_lengths),12);
for i = 1:numel(fit_lengths)
    [A_i,B_i] = chassis_linear_model(fit_lengths(i),cfg.mass);
    K_i = lqr(A_i,B_i,Q,R);
    gain_table(i,:) = reshape(K_i.',1,12);
end
coefficients = zeros(12,4);
for i = 1:12
    coefficients(i,:) = polyfit(fit_lengths,gain_table(:,i).',3);
end

result = struct();
result.Q = Q;
result.R = R;
result.K_nominal = K_nom;
result.fit_lengths = fit_lengths;
result.gain_coefficients = coefficients;
result.objective = best.f;
result.baseline_objective = baseline_objective;
result.search_objective = search_objective;
result.search_exitflag = search_exitflag;
result.metrics = metrics;
result.config = cfg;

if nargin < 1 || isempty(output_folder)
    output_folder = fileparts(mfilename('fullpath'));
end
if ~isfolder(output_folder)
    mkdir(output_folder);
end
save(fullfile(output_folder,'lqr_qr_optimized.mat'),'result');
write_coefficients(fullfile(output_folder,'lqr_qr_optimized_poly_coeff.txt'),coefficients);

fprintf('\n===== Best diagonal Q/R =====\n');
disp(Q);
disp(R);
fprintf('Nominal K at L=0.19 m:\n');
disp(K_nom);
fprintf('Objective = %.6g\n', best.f);
fprintf('Original Q/R objective on this model = %.6g\n',baseline_objective);
fprintf('Worst continuous real pole = %.6f\n', metrics.worst_real_pole);
fprintf('Worst 3 ms discrete radius = %.9f\n', metrics.worst_discrete_radius);
fprintf('Worst speed-loop/filter radius = %.9f\n', ...
    metrics.worst_observer_discrete_radius);
fprintf('Worst normalized input = [%.3f %.3f]\n', ...
    metrics.worst_input_ratio(1), metrics.worst_input_ratio(2));
fprintf('Worst final normalized state = %.6f\n', metrics.worst_final_state);
fprintf('Saved: %s\n',fullfile(output_folder,'lqr_qr_optimized.mat'));
fprintf('Saved: %s\n',fullfile(output_folder,'lqr_qr_optimized_poly_coeff.txt'));
end

function write_coefficients(filename,coefficients)
fid = fopen(filename,'w');
if fid < 0
    error('Could not open coefficient output: %s',filename);
end
cleanup = onCleanup(@()fclose(fid));
for i = 1:size(coefficients,1)
    fprintf(fid,'%.6f,   %.6f,   %.6f,   %.6f,\n',coefficients(i,:));
end
end

function cost = objective(z,cfg)
q = exp(z(1:6));
r = exp(z(7:8));
metrics = evaluate(q,r,cfg);

% Main performance term, plus explicit robustness and saturation penalties.
cost = metrics.integrated_state_cost ...
    + 0.08*metrics.integrated_input_cost ...
    + 20*metrics.saturation_cost ...
    + 200*metrics.worst_final_state^2 ...
    + 1000*max(0,metrics.worst_real_pole)^2 ...
    + 1000*max(0,metrics.worst_discrete_radius-0.995)^2 ...
    + 1000*max(0,metrics.worst_observer_discrete_radius-0.995)^2;

% Keep the search in a numerically and mechanically reasonable region.
cost = cost + 1e-3*sum(z.^2);
if ~isfinite(cost)
    cost = 1e30;
end
end

function metrics = evaluate(q,r,cfg)
Q = diag(q);
R = diag(r);
N = round(cfg.sim_time/cfg.Ts);

metrics.integrated_state_cost = 0;
metrics.integrated_input_cost = 0;
metrics.saturation_cost = 0;
metrics.worst_real_pole = -inf;
metrics.worst_discrete_radius = 0;
metrics.worst_observer_discrete_radius = 0;
metrics.worst_input_ratio = [0 0];
metrics.worst_final_state = 0;
velocity_filter_alpha = cfg.Ts/(0.020+cfg.Ts);

for il = 1:numel(cfg.lengths)
    L = cfg.lengths(il);
    [A,B] = chassis_linear_model(L,cfg.mass);
    try
        K = lqr(A,B,Q,R);
    catch
        metrics.worst_real_pole = inf;
        metrics.worst_discrete_radius = inf;
        metrics.integrated_state_cost = inf;
        return;
    end

    % Exact zero-order-hold discretization for the 3 ms controller period.
    aug = expm([A B; zeros(2,8)]*cfg.Ts);
    Ad = aug(1:6,1:6);
    Bd = aug(1:6,7:8);

    real_pole = max(real(eig(A-B*K)));
    discrete_radius = max(abs(eig(Ad-Bd*K)));
    metrics.worst_real_pole = max(metrics.worst_real_pole,real_pole);
    metrics.worst_discrete_radius = max(metrics.worst_discrete_radius,discrete_radius);

    % Match the firmware balance path: position is power-scaled, while
    % velocity feedback is replaced by the Kp=2.5 speed PID output.
    conversion = eye(6);
    conversion(3,1) = L;
    conversion(4,2) = L;
    speed_measure = conversion(4,:);
    for power = [0.6 0.8 1.0]
        state_scale = diag([1 1 power 0 1 1]);
        speed_gain = K(:,4)*2.5*power;
        closed = zeros(7);
        closed(1:6,1:6) = Ad-Bd*(K*state_scale*conversion ...
            + speed_gain*(velocity_filter_alpha*speed_measure));
        closed(1:6,7) = -Bd*speed_gain*(1-velocity_filter_alpha);
        closed(7,1:6) = velocity_filter_alpha*speed_measure;
        closed(7,7) = 1-velocity_filter_alpha;
        metrics.worst_observer_discrete_radius = max( ...
            metrics.worst_observer_discrete_radius,max(abs(eig(closed))));
    end

    for ix = 1:size(cfg.x0,1)
        x = cfg.x0(ix,:).';
        for k = 1:N
            u = -K*x;
            u_sat = min(max(u,-cfg.u_max),cfg.u_max);
            x_n = x./cfg.x_scale;
            u_n = u./cfg.u_max;
            sat_n = (u-u_sat)./cfg.u_max;

            metrics.integrated_state_cost = metrics.integrated_state_cost ...
                + sum(x_n.^2)*cfg.Ts;
            metrics.integrated_input_cost = metrics.integrated_input_cost ...
                + sum(u_n.^2)*cfg.Ts;
            metrics.saturation_cost = metrics.saturation_cost ...
                + sum(sat_n.^2)*cfg.Ts;
            metrics.worst_input_ratio = max(metrics.worst_input_ratio,abs(u_sat./cfg.u_max).');
            x = Ad*x + Bd*u_sat;
        end
        metrics.worst_final_state = max(metrics.worst_final_state, ...
            norm(x./cfg.x_scale));
    end
end
end
