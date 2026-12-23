function n12_pred_error(shard, nsh, only)
%N12_PRED_ERROR  Error of the payload-force estimate with and without prediction, circle, logged observer state.
%
%   n12_pred_error(3, 14)        % shard 3 of 14 of the 40 segments of s40.txt: W, PA, PAW, with sensor noise
%   n12_pred_error(3, 14, 1)     % the first flight only (test)
%   n12_pred_error(99, 14)       % controls: constant wind without noise (PA, PAW) and with noise (PA)
%   n12_pred_error(98, 14)       % test of the check itself: it must see a horizon that is wrong by 1 ms
%
%  Controllers: W = measured wind on the vehicle, no prediction; PA = W + payload prediction 290 ms ahead; PAW = PA with
%  1 + 0.5 on the wind feed-forward. Quantities [N]: see n12_terms.m. Two checks stop the job: the estimate rebuilt from the
%  logged state must equal the logged output of the prediction block, and every log must be complete.
%  Writes results/n12/n12_<shard>.mat after every flight and resumes from it.
TAU = 0.29;
if shard == 99
    J = {'const 0', 'PA', false; 'const 0', 'PAW', false; 'const 5', 'PA', false; 'const 5', 'PAW', false
         'const 8', 'PA', false; 'const 8', 'PAW', false; 'const 0', 'PA', true; 'const 8', 'PA', true};
elseif shard == 98
    J = {'const 5', 'PA', false; 'const 5', 'W', false; 'wind_expl_t150_i0054.mat', 'PA', true};
else
    s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', 's40.txt')), sprintf('\r'), '')), sprintf('\n'))';
    assert(numel(s) == 40, 'n12: segment list.');
    s = s(shard:nsh:end);
    J = cell(0, 3);
    for i = 1:numel(s), J = [J; {s{i}, 'W', true; s{i}, 'PA', true; s{i}, 'PAW', true}]; end %#ok<AGROW>
end
if nargin > 2, J = J(1:min(only, size(J, 1)), :); end
out = fullfile(repo_root(), 'results', 'n12');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n12_%02d.mat', shard));
n = size(J, 1);  res = cell(n, 1);
if exist(fn, 'file') == 2, Z = load(fn); res = Z.res; end
for k = 1:n
    if ~isempty(res{k}), continue; end
    tc = tic;
    r = fly(J{k, :}, TAU, shard == 98);
    res{k} = r;
    save(fn, 'J', 'res', 'shard', 'nsh');
    nm = J{k, 1};  if strncmp(nm, 'wind_', 5), nm = nm(6:end-4); end
    fprintf(['N12 | %s | %-3s | noise %d | err %.6f | a0 %.5f | a1 %.5f | a0max %.5f | a1max %.5f | e0 %.5f | e1 %.5f | ' ...
        'eL %.5f | F %.5f | share %.3f %.3f | chk %.1e | %s (%.0f s)\n'], nm, J{k, 2}, J{k, 3}, r.err, r.a0, r.a1, r.a0max, ...
        r.a1max, r.e0, r.e1, r.eL, r.F, r.share, r.chk, r.flag, toc(tc));
end
end

function r = fly(wind, ctrl, noise, tau, shard98)
r = struct('err', NaN, 'a0', NaN, 'a1', NaN, 'a0max', NaN, 'a1max', NaN, 'e0', NaN, 'e1', NaN, 'eL', NaN, 'F', NaN, ...
    'share', [NaN NaN], 'chk', NaN, 'flag', '');
f = wind;
if strncmp(wind, 'const', 5), f = wind_file(str2double(wind(7:end)), 201); end
tap_state();
col = 'g_psens';  x = {};
if strcmp(ctrl, 'W'), col = 'g_sens'; end
if strcmp(ctrl, 'PAW'), x = {'P2PredScale', [1 1 1 1.5]}; end
if ~noise, x = [x, {'P2SensorNoise', false}]; end
[R, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {col}, 'Cond', 'Test 4', 'L', 1.0, 'MP', 0.5, ...
    'DoHarm', [0 1], 'TauPred', tau, 'TauPrev', 0, x{:}, ...
    'KeepLog', {'n12_z_log', 'p2_nu_c_log', 'dmf_pred_log', 'dmf_true_log', 'dlf_true_log', 'dlf_hat_log'});
try, Simulink.sdi.clear; catch, end
m = M.(col);
if isfield(m, 'crashed') && m.crashed,       r.flag = 'crash';  return
elseif isfield(m, 'diverged') && m.diverged, r.flag = 'diverged';  return
elseif isfield(m, 'p2') && m.p2.phys_div,    r.flag = 'phys_div';  return
elseif isfield(m, 'p2') && m.p2.num_flag,    r.flag = 'num_flag';  return
end
r.err = m.mean;
g = R.(col).log;
sig = 1.575;  T = 2 * pi / sig;  h = T / 400;            % 400 samples per lap
t = (140 - T/2 : h : 140 + 14.5 * T + tau + h)';
[A, B, l] = build_do_matrices(sig, [0 1], [0.10 0.08 0.10]);
at = @(w, how) resample_log(w, t, how);
if strcmp(ctrl, 'W'), Q = B; else, Q = B * expm(A * tau); end
z = g.n12_z_log;                                         % xi_hat = z + l*[gamma; nu] at the steps of the log; the
v = resample_log(g.p2_nu_c_log, z.t + 1e-7, 'previous');  % gamma columns of l are zero, nu is held between its samples
z.v = z.v + v * l(:, 4:6)';
k = z.t >= 150 & z.t < 160;
c = z.v(k, :) * Q' - resample_log(g.dmf_pred_log, z.t(k) + 1e-7, 'previous');
r.chk = max(abs(c(:)));
if shard98
    pr = resample_log(g.dmf_pred_log, z.t(k) + 1e-7, 'previous');
    w1 = z.v(k, :) * (B * expm(A * (tau + 1e-3)))' - pr;  w2 = z.v(k, :) * B' - pr;
    fprintf(['N12 check | %s %s | samples %d of %d | t %.4f..%.4f | pred rms %.6f | diff max %.17g, exactly zero %.4f | ' ...
        'horizon + 1 ms: max %.3e | no rotation: max %.3e | expm - [cos sin] %.17g %.17g | class %s %s\n'], wind, ctrl, ...
        sum(k), numel(k), z.t(find(k, 1)), z.t(find(k, 1, 'last')), sqrt(mean(pr(:).^2)), r.chk, mean(c(:) == 0), ...
        max(abs(w1(:))), max(abs(w2(:))), Q(1, 2) - cos(sig * tau), Q(1, 3) - sin(sig * tau), class(z.v), class(pr));
end
assert(r.chk < 1e-6, 'n12: rebuilt estimate differs from the log by %.3e N.', r.chk);
xh = at(z, 'linear');
D = at(g.dmf_true_log, 'linear') + at(g.dlf_true_log, 'linear') - at(g.dlf_hat_log, 'previous');
q = n12_terms(t, D(:, 1:2), xh(:, 1:6), A(1:6, 1:6), B(1:2, 1:6), tau, sig, 140, 14);
for n = fieldnames(q)', r.(n{1}) = q.(n{1}); end
P = at(g.dmf_true_log, 'linear');  s = t >= 140 & t < 140 + 14 * T;
P = P(s, 1:2);  P = P - mean(P, 1);  r.F = sqrt(mean(sum(P.^2, 2)));
end

function v = resample_log(w, t, how)
assert(w.ok, 'n12: log missing (%s).', w.why);
[tu, i] = unique(w.t, 'last');
assert(tu(end) >= t(end) - 0.02, 'n12: log ends at %.2f s.', tu(end));
v = interp1(tu, w.v(i, :), t, how, 'extrap');
end

function tap_state()
%TAP_STATE  In memory only, once: a sink on the state of the payload observer (Int_z).
mdl = 'baseline1';
if ~bdIsLoaded(mdl), load_system(mdl); end
po = [mdl '/Position_Observers'];
if getSimulinkBlockHandle([po '/N12_z']) > 0, return; end
add_block('simulink/Sinks/To Workspace', [po '/N12_z'], 'VariableName', 'n12_z_log', 'SaveFormat', 'Structure With Time', ...
    'MaxDataPoints', 'inf', 'Decimation', '1', 'SampleTime', '-1', 'Position', [100 20 180 40]);
add_line(po, 'Int_z/1', 'N12_z/1');
end

function f = wind_file(U, stop)
S = struct();
S.fs = 20;  S.plant_fs = 20;  S.t = (0:0.05:stop)';  S.t_plant = S.t;
w = zeros(numel(S.t), 3);  w(:, 1) = U;
S.w_true = w;  S.w_meas = w;  S.w_plant = w;
S.sensor_noise = 0;  S.sensor_bias = 0;  S.source = 'synthetic';  S.wind_type = 0;  S.index = 0;  S.seed = 0;
S.mean_dir_deg = 0;  S.rotated = 0;  S.duration_s = stop;
S.tau_ms = 150;  S.window_s = 30;  S.t_valid_from = 30;  S.skill_check = 0;           % the wind prediction is not used
S.t_pred = S.t(S.t >= 30 - 1e-9);  S.w_hat = zeros(numel(S.t_pred), 3);  S.w_hat(:, 1) = U;
f = fullfile(tempdir, 'n12wind_i0001.mat');
save(f, '-struct', 'S');
end
