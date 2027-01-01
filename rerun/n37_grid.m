function n37_grid(g, shard, nsh, only)
%N37_GRID  The horizon from one formula (horizon_ms.m) at a fixed value, 40 development circle segments of s40.txt.
%
%   n37_grid(1, 1, 2)          % group 1..22 of the table below, shard 1 of 2
%   n37_grid(1, 1, 2, 1)       % the first segment only (test)
%
%  Groups 1 to 9: conditions whose other horizons are known (n18_forty, n20_speed, n21_middle); the value of the formula only.
%  Groups 10 to 15: conditions that were never flown; no prediction and 0.8, 0.9, 1, 1.1 and 1.2 times the value of the formula.
%  Groups 16 to 22: no prediction is flown elsewhere; the formula without the 1 + 0.5 on the wind feed-forward (PA-MOBADC), for the five
%  configurations of n18_forty and the two speeds of n20_speed.
%  The values belong to the force path of the model; table printed by the formula before the flights. Same call as n20_speed.
C = [ 0.25 1.0 1.575 511;  0.30 1.0 1.575 442;  0.35 1.0 1.575 391;  0.40 1.0 1.575 351;  0.65 1.0 1.575 242
      0.50 0.5 1.575 332;  0.50 1.5 1.575 256;  0.50 1.0 1.0   474;  0.50 1.0 2.0   225
      0.20 1.0 1.575 601;  0.80 1.0 1.575 210;  0.30 0.5 1.575 498;  0.65 1.5 1.575 213;  0.30 1.0 1.0   748;  0.65 1.0 2.0   190
      0.25 1.0 1.575 511;  0.50 1.0 1.575 294;  0.65 1.0 1.575 242;  0.50 0.5 1.575 332;  0.50 1.5 1.575 256;  0.50 1.0 1.0 474;  0.50 1.0 2.0 225 ];                                                 % payload [kg], cable [m], speed [rad/s], horizon of the formula [ms]
c = C(g, :);
J = c(4);  if g > 9 && g < 16, J = [0, round(c(4) * [0.8 0.9 1 1.1 1.2])]; end
d = g < 16;  N = {'Test 4', 'Circle 1.0', 'Circle 2.0'};  cond = N{1 + (c(3) == 1) + 2 * (c(3) == 2)};
s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', 's40.txt')), sprintf('\r'), '')), sprintf('\n'))';
assert(numel(s) == 40, 'n37: segment list.');
s = s(shard:nsh:end);
if nargin > 3, s = s(1:min(only, numel(s))); end
for i = 1:numel(s)
    for k = 1:numel(J)
        tc = tic;
        [~, M] = pa_configs(s{i}, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, ...
            'PayloadWind', 0.5, 'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, ...
            'Cond', cond, 'L', c(2), 'MP', c(1), 'DoHarm', [0 1], 'TauPred', J(k) / 1000, 'TauPrev', 0, 'Stop', 200, 'P2PredScale', [1 1 1 1 + 0.5 * d]);
        try, Simulink.sdi.clear; catch, end
        b = @(v) evalin('base', v);
        assert(b('tau_prev') == 0 && abs(b('tau_pred') - J(k) / 1000) < 1e-12, 'n37:horizon', 'the horizon was not set');
        assert(abs(b('w_traj') - c(3)) < 1e-12 && abs(max(b('do_w')) - c(3)) < 1e-12 && abs(b('m') - 1.121) < 1e-12, 'n37:speed', 'speed or mass');
        if i == 1 && k == 1                                                     % the value of the table, from the gains of the model
            [t, ~] = horizon_ms(model_path(c(3), b), c(1), c(2), c(3));
            fprintf('N37 F | %.2f | %.1f | %.3f | formula %.2f table %d\n', c(1), c(2), c(3), t, c(4));
            assert(abs(t - c(4)) < 1, 'n37:table', 'the formula does not give the value of the table');
        end
        m = M.g_psens;  f = '';  v = NaN;                                       % validity as in n20_speed
        if isfield(m, 'crashed') && m.crashed,          f = 'crash';
        elseif isfield(m, 'diverged') && m.diverged,    f = 'diverged';
        elseif isfield(m, 'p2') && m.p2.phys_div,       f = 'phys_div';
        elseif isfield(m, 'p2') && m.p2.num_flag,       f = 'num_flag';
        else, v = m.mean;
        end
        fprintf('N37 G | %.2f | %.1f | %.3f | %s | drag %d | pred %3d | %.6f | %s | (%.0f s)\n', c(1), c(2), c(3), s{i}(6:end-4), d, J(k), v, f, toc(tc));
    end
end
end

function H = model_path(sg, b)
%MODEL_PATH  Force path of the model at sg: hold of the force command, attitude loop with its observer, motor lag.
s = 1i * sg;  Ke = b('K_eta');  Ko = b('K_omega');  I = [0.01, 0.0082];  H = [0 0];
for a = 1:2
    P = 1 / (I(a) * s^2);  m = 1 / (0.017 * s + 1) * (1 - exp(-s * 1e-3)) / (s * 1e-3);
    D = s^3 + 50 * s^2 + 833 * s + 3906;  q = 1 - 3906 / D;
    H(a) = P * m * Ke(a, a) / (q + P * m * (Ke(a, a) + Ko(a, a) * s + I(a) * 3906 * s^2 / D)) * (1 - exp(-s * 0.008)) / (s * 0.008);
end
end
