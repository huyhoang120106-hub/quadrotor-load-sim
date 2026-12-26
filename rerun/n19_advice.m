function n19_advice(part, shard, nsh, only)
%N19_ADVICE  A delay that varies (part 1), a reference without a period (part 2) and one with known frequencies (part 3),
%            on the 40 development circle segments of s40.txt, at 0.5 kg and 1.0 m.
%
%   n19_advice(1, 3, 12)       % part, shard 3 of 12
%   n19_advice(1, 3, 12, 1)    % the first segment only (test)
%
%  Parts 4 and 5: the references of parts 2 and 3 with the reference acceleration advanced by 180 ms and no prediction.
%
%  Same calls as n15_horizon and part 2 of n7_varying_delay (column g_psens, nominal P2). 'drag' adds 1 + 0.5 on the wind
%  feed-forward. Part 1: the delay block is added IN MEMORY; the control has the block at 0 ms. Part 2: traj_type 5 is written
%  into the reference block IN MEMORY (sync_eml_blocks). Observer: 'circle' = constant and 1.575 rad/s, 'pendulum' = constant
%  and the pendulum frequency, 'exact' = the four frequencies of the sines and the pendulum.
%  Writes results/n19/n19_p<part>_<shard>.mat after every flight and resumes from it.
L = 1.0;  mp = 0.5;  prev = 180 * (part > 3);                                     % advance of the reference [ms]
if part == 1                                                                     % name, drag, pred [ms], extra
    J = {'none', 1, 290, ''; 'constant', 1, 0, ''; 'constant', 1, 290, ''; 'constant', 1, 344, ''};
    for p = {'sine 20', 'sine 3', 'random'}
        J = [J; {p{1}, 1, 0, ''; p{1}, 1, 290, ''; p{1}, 1, 344, ''; p{1}, 1, 290, 'follow'}]; %#ok<AGROW>
    end
    cond = 'Test 4';
elseif part == 2 || part == 4
    J = {};
    for d = [0 1]
        if part == 4, J = [J; {'pendulum', d, 0, 'preview'; 'circle', d, 0, 'preview'}]; continue; end %#ok<AGROW>
        for h = [0 82 290], J = [J; {'pendulum', d, h, ''}]; end %#ok<AGROW>
        for h = [0 290], J = [J; {'circle', d, h, ''}]; end %#ok<AGROW>
    end
    cond = 'Point to point';
    assert(sync_eml_blocks('Apply', true), 'n19:sync', 'the reference was not written into the model');
else
    J = {'exact', 0, 0, ''; 'exact', 0, 170, ''; 'exact', 1, 0, ''; 'exact', 1, 170, ''; 'circle', 0, 0, ''; 'circle', 0, 290, ''};
    if part == 5, J = {'exact', 0, 0, 'preview'; 'exact', 1, 0, 'preview'; 'circle', 0, 0, 'preview'}; end
    cond = 'Multisine';
    evalc('evalin(''base'', ''init_MOBADC_params'')');
    C = op_set('Multisine');
    exact = im_oracle_axis(C.traj_type, C.traj_par, C.w_traj, L);
end
s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', 's40.txt')), sprintf('\r'), '')), sprintf('\n'))';
assert(numel(s) == 40, 'n19: segment list.');
s = s(shard:nsh:end);
if nargin > 3, s = s(1:min(only, numel(s))); end
out = fullfile(repo_root(), 'results', 'n19');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n19_p%d_%02d.mat', part, shard));
V = nan(numel(s), size(J, 1));  F = repmat({''}, size(V));  done = false(size(V));
if exist(fn, 'file') == 2, Z = load(fn); V = Z.V; F = Z.F; done = Z.done; end
if part == 1, insert_delay(); end
for i = 1:numel(s)
    for k = find(~done(i, :))
        tc = tic;
        im = {'DoHarm', [0 1]};  x = {};
        if strcmp(J{k, 1}, 'pendulum'), im = {'DoWAxis', im_oracle_axis(0, zeros(4, 1), 1.575, L)}; end
        if strcmp(J{k, 1}, 'exact'), im = {'DoWAxis', exact}; end
        if J{k, 2}, x = {'P2PredScale', [1 1 1 1.5]}; end
        if part == 1
            d = delay_ms(J{k, 1});
            t = (0:numel(d)-1)' * 1e-3;
            assignin('base', 'n7_d', [t, min(d, (0:numel(d)-1)')]);              % never more than the time elapsed
            dt = zeros(size(d));
            if strcmp(J{k, 4}, 'follow'), dt = 2.7e-3 * d(8 * floor((0:numel(d)-1)' / 8) + 1); end
            assignin('base', 'n7_dtau', [t, dt]);
        end
        [~, M] = pa_configs(s{i}, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, ...
            'PayloadWind', 0.5, 'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, ...
            'Cond', cond, 'L', L, 'MP', mp, im{:}, 'TauPred', J{k, 3} / 1000, 'TauPrev', prev / 1000, x{:});
        try, Simulink.sdi.clear; catch, end
        b = @(v) evalin('base', v);
        assert(abs(b('tau_prev') - prev / 1000) < 1e-12 && abs(b('tau_pred') - J{k, 3} / 1000) < 1e-12, 'n19:horizon', 'the horizon was not set');
        if any(part == [1 2 4])
            w = 1.575;  if strcmp(J{k, 1}, 'pendulum'), w = sqrt(9.81 / L); end
            assert(abs(max(b('do_w')) - w) < 1e-9, 'n19:observer', 'the frequency of the observer was not set');
            assert(b('traj_type') == 1 + 4 * (part ~= 1), 'n19:reference', 'the reference was not set');
        end
        m = M.g_psens;                                                          % validity as in n6_horizon_choice
        if isfield(m, 'crashed') && m.crashed,          F{i, k} = 'crash';
        elseif isfield(m, 'diverged') && m.diverged,    F{i, k} = 'diverged';
        elseif isfield(m, 'p2') && m.p2.phys_div,       F{i, k} = 'phys_div';
        elseif isfield(m, 'p2') && m.p2.num_flag,       F{i, k} = 'num_flag';
        else, V(i, k) = m.mean;
        end
        done(i, k) = true;
        save(fn, 's', 'J', 'V', 'F', 'done', 'mp', 'L', 'part', 'shard', 'nsh');
        fprintf('N19 | %d | %s | drag %d | %s | pred %3d | %s | %.6f | %s | (%.0f s)\n', part, s{i}(6:end-4), J{k, 2}, ...
            J{k, 1}, J{k, 3}, J{k, 4}, V(i, k), F{i, k}, toc(tc));
    end
end
end

function d = delay_ms(nm)
%DELAY_MS  Added delay [ms, whole numbers] on the 1 ms grid of a 200 s flight, 0 to 40 with mean 20.
N = 200001;  t = (0:N-1)' * 1e-3;
switch nm
    case 'none',     d = zeros(N, 1);
    case 'constant', d = 20 * ones(N, 1);
    case 'sine 20',  d = round(20 + 20 * sin(2*pi*t/20));
    case 'sine 3',   d = round(20 + 20 * sin(2*pi*t/3));
    case 'random'                                            % Park-Miller, one value per position sample
        x = 20240601;  u = zeros(ceil(N/8), 1);
        for i = 1:numel(u), x = mod(x * 16807, 2147483647);  u(i) = x / 2147483647; end
        d = kron(floor(41 * u), ones(8, 1));  d = d(1:N);
    otherwise, error('n19: unknown pattern ''%s''.', nm);
end
end

function insert_delay()
%INSERT_DELAY  In memory only: V_Fcmd_d -> 1 ms hold -> variable delay n7_d -> o_Fcmd_c; tau_pred + n7_dtau.
mdl = 'baseline1';
if ~bdIsLoaded(mdl), load_system(mdl); end
b = find_system(mdl, 'LookUnderMasks', 'all', 'MatchFilter', @Simulink.match.allVariants, 'Name', 'V_Fcmd_d');
assert(numel(b) == 1, 'n19: V_Fcmd_d found %d times.', numel(b));
ch = get_param(b{1}, 'Parent');
delete_line(ch, 'V_Fcmd_d/1', 'o_Fcmd_c/1');
add_block('simulink/Discrete/Zero-Order Hold', [ch '/N7_hold'], 'SampleTime', '1e-3', 'Position', [1140 760 1170 790]);
add_block('simulink/Discrete/Delay', [ch '/N7_delay'], 'DelayLengthSource', 'Input port', 'DelayLengthUpperLimit', '100', ...
    'InitialCondition', '0', 'SampleTime', '1e-3', 'Position', [1200 755 1240 795]);
src(ch, 'N7_d', 'n7_d', [1140 720 1180 740]);
add_line(ch, 'V_Fcmd_d/1', 'N7_hold/1');  add_line(ch, 'N7_hold/1', 'N7_delay/1');
add_line(ch, 'N7_d/1', 'N7_delay/2');     add_line(ch, 'N7_delay/1', 'o_Fcmd_c/1');

b = find_system(mdl, 'LookUnderMasks', 'all', 'MatchFilter', @Simulink.match.allVariants, 'Name', 'PP_tau');
assert(numel(b) == 1, 'n19: PP_tau found %d times.', numel(b));
pr = get_param(b{1}, 'Parent');
delete_line(pr, 'PP_tau/1', 'pred_fcn/7');
src(pr, 'N7_dtau', 'n7_dtau', [40 440 140 470]);
add_block('simulink/Math Operations/Sum', [pr '/N7_sum'], 'Inputs', '++', 'Position', [180 395 200 425]);
add_line(pr, 'PP_tau/1', 'N7_sum/1');  add_line(pr, 'N7_dtau/1', 'N7_sum/2');  add_line(pr, 'N7_sum/1', 'pred_fcn/7');
end

function src(sys, nm, var, pos)
add_block('simulink/Sources/From Workspace', [sys '/' nm], 'VariableName', var, 'SampleTime', '1e-3', ...
    'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', 'Position', pos);
end
