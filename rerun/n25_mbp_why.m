function n25_mbp_why(grp, shard, nsh, only)
%N25_MBP_WHY  Two further questions on the open-loop pendulum model (MBP), additions to n24_mbp.m.
%
%   n25_mbp_why(1, 2, 6)         % group 1, shard 2 of 6
%   n25_mbp_why(1, 2, 6, 1)      % the first flight only (test)
%
%  Group 1: hover, 43 segments (s40hover.txt): model with a cable length ('L') or a payload mass ('m') 20 % too large, driven
%           by the commanded acceleration ('cmd') or by the accelerometer ('meas'). The plant is unchanged.
%  Group 2: circle, 40 segments (s40.txt): cmd with the model force 260 and 290 ms ahead, but without the direct term of the
%           acceleration in the force ahead ('cmd nd'); meas 290 ms with the two wrong parameters.
%  Group 3: circle, constant wind of 5 m/s, no noise: MOBADC-W (no model, no prediction) with the gains of the position law
%           times 1, 1.1, 1.2 and 1.25.
%  Group 4: hover, 43 segments: the observer holds the pendulum frequency of a cable 20 % too long ('oL'): PA, PAW, and MBP with the
%           same wrong length in the model (cmd, meas).
%  Output as in n24_mbp.m; results/n25/.
%  Writes results/n25/ after every flight and resumes from it.
J = cell(0, 4);                                          % wind, condition, controller, horizon of the model force [ms]
if grp == 1
    s = lines_of('s40hover.txt');  assert(numel(s) == 43, 'n25: segment list.');
    for f = s(shard:nsh:end)', for c = {'cmd L', 'cmd m', 'meas L', 'meas m'}, J = [J; {f{1}, 'Hover', c{1}, 0}]; end, end %#ok<AGROW>
elseif grp == 2
    s = lines_of('s40.txt');  assert(numel(s) == 40, 'n25: segment list.');
    K = {'cmd nd', 260; 'cmd nd', 290; 'meas L', 290; 'meas m', 290};
    for f = s(shard:nsh:end)', for k = 1:size(K, 1), J = [J; {f{1}, 'Test 4', K{k, :}}]; end, end %#ok<AGROW>
elseif grp == 3
    for c = {'W 1', 'W 1.1', 'W 1.2', 'W 1.25'}, J = [J; {'const 5', 'Test 4', c{1}, 0}]; end %#ok<AGROW>
    J = J(shard:nsh:end, :);
elseif grp == 4
    s = lines_of('s40hover.txt');  assert(numel(s) == 43, 'n25: segment list.');
    for f = s(shard:nsh:end)', for c = {'PA oL', 'PAW oL', 'cmd oL', 'meas oL'}, J = [J; {f{1}, 'Hover', c{1}, 0}]; end, end %#ok<AGROW>
else
    error('n25: group 1..4.');
end
if nargin > 3, J = J(1:min(only, size(J, 1)), :); end
out = fullfile(repo_root(), 'results', 'n25');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n25_%d_%02d.mat', grp, shard));
res = cell(size(J, 1), 1);
if exist(fn, 'file') == 2, Z = load(fn); res = Z.res; end
for k = 1:size(J, 1)
    if ~isempty(res{k}), continue; end
    tc = tic;
    r = fly(J{k, :});  res{k} = r;
    save(fn, 'J', 'res', 'grp', 'shard', 'nsh');
    nm = J{k, 1};  if strncmp(nm, 'wind_', 5), nm = nm(6:end-4); end
    fprintf('N25 | %d | %s | %-6s | %-7s | %3d | err %.6f | dF %.4f | F %.4f | end %.1f | tau %.2f %.5f %.5f | %s (%.0f s)\n', ...
        grp, nm, J{k, 2:4}, r.err, r.dF, r.F, r.tend, r.tau, r.flag, toc(tc));
    fprintf('N25w | %s | %-6s | %-7s | %3d | dF%s | e%s | cl%s\n', nm, J{k, 2:4}, sprintf(' %.4f', r.wd), ...
        sprintf(' %.2f', 1000 * r.we), sprintf(' %.3f', r.wc));
end
end

function r = fly(wind, cond, ctrl, tm)
r = struct('err', NaN, 'dF', NaN, 'F', NaN, 'tend', NaN, 'tau', nan(1, 3), 'wd', nan(1, 20), 'we', nan(1, 20), ...
    'wc', nan(1, 20), 'flag', '');
circle = strcmp(cond, 'Test 4');  q = strsplit(wind, ' ');  still = strcmp(q{1}, 'const');
f = wind;  x = {};  v = strsplit(ctrl, ' ');  gain = 1;  mask = ones(30, 1);
if still, f = wind_file(str2double(q{2}));  x = {'P2SensorNoise', false}; end
if circle
    im = {'DoHarm', [0 1]};  tau = 0.29;
else
    evalc('evalin(''base'', ''init_MOBADC_params'')');
    C = op_set('Hover');
    Lo = 1.0;  if strcmp(v{2}, 'oL'), Lo = 1.2; end        % cable length behind the frequency of the observer
    im = {'DoWAxis', im_oracle_axis(C.traj_type, C.traj_par, C.w_traj, Lo)};  tau = 0;
end
col = 'g_psens';  m3 = {'P2M3', true, 'P2M3TauMs', tm, 'P2M3Acc', v{1}};
switch v{2}
    case 'L',  x = [x, {'P2PredScale', [1.2 1 1 1]}];                             % [length, mass, drag, wind feed-forward]
    case 'm',  x = [x, {'P2PredScale', [1 1.2 1 1]}];
    case 'nd', mask(15) = 0;                                                      % Gam_t(1, 2) of p2_m3_prm
    case 'oL'
        if strcmp(v{1}, 'PA'), m3 = {};
        elseif strcmp(v{1}, 'PAW'), m3 = {};  x = [x, {'P2PredScale', [1 1 1 1.5]}];
        else, x = [x, {'P2PredScale', [1.2 1 1 1]}];
        end
    otherwise, gain = str2double(v{2});  col = 'g_sens';  m3 = {};
end
tap_model(mask, gain);
[R, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {col}, 'Cond', cond, 'L', 1.0, 'MP', 0.5, ...
    im{:}, 'TauPred', tau, 'TauPrev', 0, m3{:}, x{:}, ...
    'KeepLog', {'dmf_true_log', 'p2_m3_log', 'eta_d_log'});
try, Simulink.sdi.clear; catch, end
m = M.(col);
if isfield(m, 'crashed') && m.crashed, r.flag = ['crash ' strrep(m.crash_msg(1:min(end, 160)), newline, ' ')];  return; end
if m.diverged, r.flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div, r.flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag, r.flag = 'num_flag';
else, r.err = m.mean;
end
g = R.(col).log;
r.tend = g.dmf_true_log.t(end);
t = (0:0.01:min(200, r.tend) - 0.01)';
D = at(g.dmf_true_log, t);  E = at(g.eta_d_log, t);
if ~isempty(m3), X = at(g.p2_m3_log, t); else, X = nan(numel(t), 6); end
cl = max(abs(E(:, 1:2)), [], 2) >= pi/6 - 1e-6;
Y = X(:, 3:4);  n = round(tm / 10);                      % the force is tm ms ahead: compare at the time it is meant for
if n > 0, Y = [Y(ones(n, 1), :); Y(1:end-n, :)]; end
d = Y - D(:, 1:2);  s = t >= 140;
if any(s) && isempty(r.flag), r.dF = rms2(d(s, :));  r.F = rms2(D(s, 1:2)); end
p = R.(col).g - R.(col).gd;  tp = R.(col).t;  p = sqrt(sum(p.^2, 2));
for i = 1:20
    k = t >= 10 * i - 10 & t < 10 * i;
    if any(k), r.wd(i) = rms2(d(k, :));  r.wc(i) = mean(cl(k)); end
    k = tp >= 10 * i - 10 & tp < 10 * i;
    if any(k), r.we(i) = mean(p(k)); end
end
end

function y = rms2(d)
y = sqrt(mean(sum(d.^2, 2)));
end

function v = at(w, t)
assert(w.ok, 'n25: log missing (%s).', w.why);
[tu, i] = unique(w.t, 'last');
v = interp1(tu, w.v(i, :), t, 'previous', 'extrap');
end

function s = lines_of(f)
s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', f)), sprintf('\r'), '')), sprintf('\n'))';
end

function f = wind_file(U)
%WIND_FILE  Constant wind U along x.
S = struct();  stop = 200;
S.fs = 20;  S.plant_fs = 20;  S.t = (0:0.05:stop + 1)';  S.t_plant = S.t;
w = zeros(numel(S.t), 3);  w(:, 1) = U;
S.w_true = w;  S.w_meas = w;  S.w_plant = w;
S.sensor_noise = 0;  S.sensor_bias = 0;  S.source = 'synthetic';  S.wind_type = 0;  S.index = 0;  S.seed = 0;
S.mean_dir_deg = 0;  S.rotated = 0;  S.duration_s = stop + 1;
S.tau_ms = 150;  S.window_s = 30;  S.t_valid_from = 30;  S.skill_check = 0;           % the wind prediction is not used
S.t_pred = S.t(S.t >= 30 - 1e-9);  S.w_hat = zeros(numel(S.t_pred), 3);  S.w_hat(:, 1) = U;
f = fullfile(tempdir, 'n25wind_i0001.mat');
save(f, '-struct', 'S');
end

function tap_model(mask, gain)
%TAP_MODEL  In memory only: factors on the parameter vector of the model and on the gains of the position law.
mdl = 'baseline1';
if ~bdIsLoaded(mdl), load_system(mdl); end
assignin('base', 'n25_mask', mask);  assignin('base', 'n25_gain', gain);
b = find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'MatchFilter', @Simulink.match.allVariants, 'BlockType', 'Constant');
val = get_param(b, 'Value');
put(b(strcmp(val, 'p2_prm_m3') | strcmp(val, 'p2_prm_m3 .* n25_mask')), 'p2_prm_m3 .* n25_mask', 1);
put(b(strcmp(val, 'Kgamma') | strcmp(val, 'n25_gain * Kgamma')), 'n25_gain * Kgamma', 1);
put(b(strcmp(val, 'Knu') | strcmp(val, 'n25_gain * Knu')), 'n25_gain * Knu', 1);
end

function put(b, e, n)
assert(numel(b) >= n, 'n25: block for %s not found.', e);
for i = 1:numel(b), if ~strcmp(get_param(b{i}, 'Value'), e), set_param(b{i}, 'Value', e); end, end
end
