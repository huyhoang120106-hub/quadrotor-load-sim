function n36_bias(shard, nsh, only)
%N36_BIAS  INDI-DE with a horizontal accelerometer bias on the circle, the figure-eight and the square. Development segments only.
%
%   n36_bias(1, 20)          % shard 1 of 20 of the segments in rerun/s40.txt
%   n36_bias(1, 20, 1)       % its first segment only (test)
%
%  INDI-DE at 32 Hz, bias 0, 0.086, 0.17 and 0.34 m/s^2 in the direction of the segment (core/p2_acc_bias_vec.m); PA = payload prediction
%  at the swept horizon of the trajectory. 0.50 kg, 1.0 m, 200 s. Printed: error (mean distance from the path, t >= 140 s), the same recomputed
%  from the series, the error of the flight without bias after a shift by -b/K_gamma, and the mean displacement along and across -b in units of b/K_gamma.
S = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', 's40.txt')), sprintf('\r'), '')), sprintf('\n'));
assert(numel(S) == 40, 'n36: list.');
S = S(shard:nsh:end);  if nargin > 2, S = S(1:min(only, end)); end
C = {'Test 4', 290; 'Fig8 off-res', 340; 'Square', 120};
t = (140:0.01:200)';
for i = 1:numel(S)
    for c = 1:3
        q = fly(S{i}, C{c, 1}, C{c, 2} / 1000, []);
        fprintf('N36 | %s | %s | PA | %s | %.6f\n', S{i}(6:end-4), C{c, 1}, q.flag, q.err);
        e0 = [];
        for b = [0 0.086 0.17 0.34]
            tc = tic;  q = fly(S{i}, C{c, 1}, 0, b);  s = '';
            if isempty(q.flag)
                e = interp1(q.t, q.e, t);
                s = sprintf('%.6f', mean(sqrt(sum(e.^2, 2))));
                if b == 0, e0 = e;
                elseif ~isempty(e0)
                    o = -q.b(:)' / 12;  u = o / norm(o);  d = mean(e - e0) / norm(o);
                    s = sprintf('%s | %.6f | %.3f %.3f', s, mean(sqrt(sum((e0 + o).^2, 2))), d * u', d * [-u(2); u(1); 0]);
                end
            end
            fprintf('N36 | %s | %s | H3 %.3f | %s | %.6f | %s | (%.0f s)\n', S{i}(6:end-4), C{c, 1}, b, q.flag, q.err, s, toc(tc));
        end
    end
end
end

function q = fly(file, cond, tau, b)
%FLY  b empty: PA; otherwise INDI-DE with the bias b.
q = struct('flag', '', 'err', NaN, 't', [], 'e', [], 'b', zeros(3, 1));
x = {};
if ~isempty(b)
    x = {'P2Cmp', 1, 'P2H3Hz', 32};
    if b > 0, x = [x, {'P2AccBias', b, 'P2AccBiasAxes', 'xy'}]; end
end
if strcmp(cond, 'Test 4')
    im = {'DoHarm', [0 1]};
else
    evalc('evalin(''base'', ''init_MOBADC_params'')');  o = op_set(cond);
    im = {'DoWAxis', im_oracle_axis(o.traj_type, o.traj_par, o.w_traj, 1.0)};
end
if ~isempty(b), tau = 0.29; end                                       % not used by INDI-DE; as in n10_sensor
[R, M] = pa_configs(file, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, 'Cond', cond, 'L', 1.0, 'MP', 0.5, im{:}, ...
    'TauPred', tau, 'TauPrev', 0, x{:});
try, Simulink.sdi.clear; catch, end
assert(all(diag(evalin('base', 'Kgamma')) == [12; 12; 35]), 'n36: gain.');
m = M.g_psens;
if isfield(m, 'crashed') && m.crashed,       q.flag = 'crash';
elseif isfield(m, 'diverged') && m.diverged, q.flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div,    q.flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag,    q.flag = 'num_flag';
else, q.err = m.mean;
end
if ~isempty(q.flag), return; end
r = R.g_psens;  [q.t, k] = unique(r.t);  q.e = r.g(k, :) - r.gd(k, :);
if ~isempty(b) && b > 0, q.b = M.cond.P2AccBiasVec; end
end
