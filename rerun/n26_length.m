function n26_length(grp, shard, nsh, only)
%N26_LENGTH  Hover with a wrong cable length in the pendulum model (MBP) and in the observer.
%
%   n26_length(2, 2, 16)         % group 2, shard 2 of 16
%   n26_length(2, 2, 16, 1)      % the first flight only (test)
%
%  Controller: name, length in the model / true length, length behind the observer's frequency / true length ('meas 1.2 1.2').
%  Group 1: constant wind with one 1-cos gust of 1 m/s and 4 s at 40 s, no noise: growth rate and frequency of the error along x.
%  Group 2: 43 segments (s40hover.txt), length wrong by -20, -10, -5, +5, +10 % in both: PAW, MBP cmd, MBP meas.
%  Writes results/n26/ after every flight and resumes from it.
J = cell(0, 4);                                          % wind, condition, controller, horizon of the model force [ms]
if grp == 1
    for c = {'meas 1 1', 'meas 1.1 1.1', 'meas 1.2 1.2', 'meas 0.9 0.9', 'meas 0.8 0.8', 'meas 1.2 1', 'cmd 1.2 1.2', 'PAW 1 1.2', 'PAW 1 0.8'}
        J = [J; {'const 0', 'Hover', c{1}, 0}; {'const 4', 'Hover', c{1}, 0}]; %#ok<AGROW>
    end
    J = J(shard:nsh:end, :);
elseif grp == 2
    s = lines_of('s40hover.txt');  assert(numel(s) == 43, 'n26: segment list.');
    for f = s(shard:nsh:end)', for r = [0.8 0.9 0.95 1.05 1.1], for c = {'PAW', 'cmd', 'meas'}
        J = [J; {f{1}, 'Hover', sprintf('%s %g %g', c{1}, r, r), 0}]; %#ok<AGROW>
    end, end, end
else
    error('n26: group 1 or 2.');
end
if nargin > 3, J = J(1:min(only, size(J, 1)), :); end
out = fullfile(repo_root(), 'results', 'n26');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n26_%d_%02d.mat', grp, shard));
res = cell(size(J, 1), 1);
if exist(fn, 'file') == 2, Z = load(fn); res = Z.res; end
for k = 1:size(J, 1)
    if ~isempty(res{k}), continue; end
    tc = tic;
    r = fly(J{k, :});  res{k} = r;
    save(fn, 'J', 'res', 'grp', 'shard', 'nsh');
    nm = J{k, 1};  if strncmp(nm, 'wind_', 5), nm = nm(6:end-4); end
    fprintf('N26 | %d | %s | %-6s | %-13s | %3d | err %.6f | dF %.4f | F %.4f | end %.1f | grow %.4f %.3f %.3f %.3f | %s (%.0f s)\n', ...
        grp, nm, J{k, 2:4}, r.err, r.dF, r.F, r.tend, r.grow, r.flag, toc(tc));
    fprintf('N26w | %s | %-6s | %-13s | %3d | dF%s | e%s | cl%s\n', nm, J{k, 2:4}, sprintf(' %.4f', r.wd), ...
        sprintf(' %.2f', 1000 * r.we), sprintf(' %.3f', r.wc));
end
end

function r = fly(wind, cond, ctrl, tm)
r = struct('grow', nan(1, 4), 'err', NaN, 'dF', NaN, 'F', NaN, 'tend', NaN, 'tau', nan(1, 3), 'wd', nan(1, 20), 'we', nan(1, 20), ...
    'wc', nan(1, 20), 'flag', '');
q = strsplit(wind, ' ');  still = strcmp(q{1}, 'const');
f = wind;  x = {};  v = strsplit(ctrl, ' ');  Lm = str2double(v{2});  Lo = str2double(v{3});
if still, f = wind_file(str2double(q{2}));  x = {'P2SensorNoise', false}; end
evalc('evalin(''base'', ''init_MOBADC_params'')');
C = op_set('Hover');
im = {'DoWAxis', im_oracle_axis(C.traj_type, C.traj_par, C.w_traj, Lo)};
col = 'g_psens';                                         % P2PredScale: [length, mass, drag, wind feed-forward]
if strcmp(v{1}, 'PAW'), m3 = {};  x = [x, {'P2PredScale', [1 1 1 1.5]}];
else, m3 = {'P2M3', true, 'P2M3TauMs', tm, 'P2M3Acc', v{1}};  x = [x, {'P2PredScale', [Lm 1 1 1]}];
end
[R, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {col}, 'Cond', cond, 'L', 1.0, 'MP', 0.5, ...
    im{:}, 'TauPred', 0, 'TauPrev', 0, m3{:}, x{:}, ...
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
if still                                                 % half peak-to-peak of the error along x in windows of 4 s from 60 s on
    e = R.(col).g(:, 1) - R.(col).gd(:, 1);  c = 62:2:min(198, r.tend - 2);  y = nan(size(c));
    for i = 1:numel(c), k = tp >= c(i) - 2 & tp < c(i) + 2;  y(i) = (max(e(k)) - min(e(k))) / 2; end
    n = find([y inf] > 0.1, 1) - 1;  c = c(1:n);  y = y(1:n);
    b = polyfit(c, log(y), 1);  tt = (60:0.01:c(end))';  [tu, i] = unique(tp, 'last');  z = interp1(tu, e(i), tt);
    z = z .* exp(-b(1) * tt);  z = (z - mean(z)) .* (0.5 - 0.5 * cos(2 * pi * (0:numel(z) - 1)' / (numel(z) - 1)));
    Z = abs(fft(z, 2^19));  w = 2 * pi * (0:2^18)' * 100 / 2^19;  Z = Z(1:2^18 + 1);  Z(w < 1) = 0;  [~, i] = max(Z);
    r.grow = [b(1), w(i), 1000 * y(1), 1000 * y(end)];   % rate [1/s], frequency [rad/s], amplitudes [mm]
end
end

function y = rms2(d)
y = sqrt(mean(sum(d.^2, 2)));
end

function v = at(w, t)
assert(w.ok, 'n26: log missing (%s).', w.why);
[tu, i] = unique(w.t, 'last');
v = interp1(tu, w.v(i, :), t, 'previous', 'extrap');
end

function s = lines_of(f)
s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', f)), sprintf('\r'), '')), sprintf('\n'))';
end

function f = wind_file(U)
%WIND_FILE  Wind along x: U plus one 1-cos gust of 1 m/s and 4 s at 40 s.
S = struct();  stop = 200;
S.fs = 20;  S.plant_fs = 20;  S.t = (0:0.05:stop + 1)';  S.t_plant = S.t;
u = S.t - 40;  w = zeros(numel(S.t), 3);  w(:, 1) = U;
k = u > 0 & u < 4;  w(k, 1) = w(k, 1) + 0.5 * (1 - cos(2 * pi * u(k) / 4));
S.w_true = w;  S.w_meas = w;  S.w_plant = w;
S.sensor_noise = 0;  S.sensor_bias = 0;  S.source = 'synthetic';  S.wind_type = 0;  S.index = 0;  S.seed = 0;
S.mean_dir_deg = 0;  S.rotated = 0;  S.duration_s = stop + 1;
S.tau_ms = 150;  S.window_s = 30;  S.t_valid_from = 30;  S.skill_check = 0;           % the wind prediction is not used
S.t_pred = S.t(S.t >= 30 - 1e-9);  S.w_hat = zeros(numel(S.t_pred), 3);  S.w_hat(:, 1) = U;
f = fullfile(tempdir, 'n26wind_i0001.mat');
save(f, '-struct', 'S');
end
