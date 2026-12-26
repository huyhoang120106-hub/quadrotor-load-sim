function n16_state_pred(seg, grp, ext)
%N16_STATE_PRED  Prediction of the vehicle's state, the reference and the payload force over the lag of the force path.
%
%   n16_state_pred(1, 1:2)     % segment 1..5 of the fixed-5, loads of table C
%
%  Same call as n14_pair (column g_psens, nominal P2, circle, DoHarm [0 1]). 'drag' adds 1 + 0.5 on the wind feed-forward.
%  A predictive extended state observer (p2_state_pred.m) is added IN MEMORY in front of the position law; the .slx is not
%  changed. It gives the law the reference, the position, the velocity and the payload force, all at t + h.
%  Horizons h: 'axis' = lag of the force path of each axis, K_omega/K_eta + Ts/2 = 66.5 ms (x) and 96.6 ms (y);
%  'common' = 82 ms on both axes. Observer poles (continuous time) [rad/s]: two for position and velocity / three for the
%  payload force, see P. tau_pred = tau_prev = 0 with the block on.
%  Controls (0.5 kg, 1.0 m, 290 ms, with the drag term): without the block, and with the block in pass-through = N12.
%  ext = 1: only the pole sets 5 and 6, beyond the edge of the first sweep, with the lag per axis, and no control.
%  Writes results/n16/n16_g<grp>_s<seg>_x<ext>.mat after every flight and resumes from it.
C = [0.25 1.0; 0.50 1.0; 0.65 1.0; 0.50 0.5; 0.50 1.5];                      % payload [kg], cable [m]
P = n16_poles();
if nargin < 3, ext = 0; end
Q = 1:4;  if ext, Q = 5:6; end
[files, ~] = p2_fixed5('Quiet', true);
f = files{seg};
out = fullfile(repo_root(), 'results', 'n16');
if ~exist(out, 'dir'), mkdir(out); end
inserted = false;
for g = grp(:).'
    mp = C(g, 1);  L = C(g, 2);
    J = {};                                                                   % name, drag, h x, h y [ms], poles, tau_pred [ms]
    if g == 2 && ~ext, J = {'no block', 1, 0, 0, 0, 290; 'block off', 1, 0, 0, 0, 290}; end
    for d = [1 0]
        for q = Q, J = [J; {'axis', d, 66.5, 96.6, q, 0}]; end %#ok<AGROW>
        if ~ext, J = [J; {'common', d, 82, 82, 3, 0}]; end %#ok<AGROW>
    end
    n = size(J, 1);
    fn = fullfile(out, sprintf('n16_g%d_s%d_x%d.mat', g, seg, ext));
    V = nan(n, 1);  F = repmat({''}, n, 1);  done = false(n, 1);
    if exist(fn, 'file') == 2, Z = load(fn); V = Z.V; F = Z.F; done = Z.done; end
    for k = find(~done(:).')
        tc = tic;
        x = {};
        if J{k, 2}, x = {'P2PredScale', [1 1 1 1.5]}; end
        if ~strcmp(J{k, 1}, 'no block')
            if ~inserted, insert_predictor();  inserted = true; end
            prm = zeros(41, 1);  prm(4:6) = [1.575; 1.121; 0.008];
            if J{k, 5} > 0, prm = n16_prm(J{k, 3} / 1000, J{k, 4} / 1000, P(J{k, 5}, :), 1.575, 1.121, 0.008); end
            assignin('base', 'n16_prm', prm);
            assignin('base', 'n16_f0', [0; 0; (1.121 + mp) * 9.81]);
        end
        [~, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, ...
            'PayloadWind', 0.5, 'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, ...
            'Cond', 'Test 4', 'L', L, 'MP', mp, 'DoHarm', [0 1], 'TauPred', J{k, 6} / 1000, 'TauPrev', 0, x{:});
        try, Simulink.sdi.clear; catch, end
        b = @(v) evalin('base', v);
        assert(b('tau_prev') == 0 && abs(b('tau_pred') - J{k, 6} / 1000) < 1e-12, 'n16:horizon', 'a horizon was not set');
        assert(abs(b('w_traj') - 1.575) < 1e-12 && abs(b('m') - 1.121) < 1e-12, 'n16:model', 'speed or mass of the predictor');
        lag = @(i) 1e3 * b(sprintf('K_omega(%d,%d)', i, i)) / b(sprintf('K_eta(%d,%d)', i, i)) + 4;
        assert(abs(lag(2) - 66.5) < 0.05 && abs(lag(1) - 96.6) < 0.05, 'n16:lag', 'lag of the force path: %.2f %.2f', lag(2), lag(1));
        m = M.g_psens;                                                        % validity as in n6_horizon_choice
        if isfield(m, 'crashed') && m.crashed,          F{k} = 'crash';
        elseif isfield(m, 'diverged') && m.diverged,    F{k} = 'diverged';
        elseif isfield(m, 'p2') && m.p2.phys_div,       F{k} = 'phys_div';
        elseif isfield(m, 'p2') && m.p2.num_flag,       F{k} = 'num_flag';
        else, V(k) = m.mean;
        end
        done(k) = true;
        if isfield(m, 'crash_msg') && ~isempty(m.crash_msg), fprintf('    crash: %s\n', m.crash_msg(1:min(end, 500))); end
        save(fn, 'J', 'V', 'F', 'done', 'mp', 'L', 'P', 'g', 'seg', 'f');
        q = [0 0];  if J{k, 5} > 0, q = P(J{k, 5}, :); end
        fprintf('N16 | %.2f | %.1f | %s | drag %d | %s | h %.1f %.1f | poles %.1f %.1f | pred %3d | %.6f | %s | (%.0f s)\n', ...
            mp, L, f(end-8:end-4), J{k, 2}, J{k, 1}, J{k, 3}, J{k, 4}, q(1), q(2), J{k, 6}, V(k), F{k}, toc(tc));
        if g == 2 && ~ext && k == 1, assert(isfinite(V(1)), 'n16: the control does not run (%s) - stopped.', F{1}); end
        if g == 2 && ~ext && k == 2, assert(V(2) == V(1), 'n16: the block in pass-through changes the result - stopped.'); end
    end
end
end

function insert_predictor()
%INSERT_PREDICTOR  In memory only: p2_state_pred between the tags and inputs 1 to 6 of Pos_Ctrl_9, at the position rate.
mdl = 'baseline1';
if ~bdIsLoaded(mdl), load_system(mdl); end
b = find_system(mdl, 'LookUnderMasks', 'all', 'MatchFilter', @Simulink.match.allVariants, 'Name', 'Pos_Ctrl_9');
assert(numel(b) == 1, 'n16: Pos_Ctrl_9 found %d times.', numel(b));
s = get_param(b{1}, 'Parent');
T = {'F_gamma_d', 'F_nu_d', 'F_acc_d', 'F_gamma', 'F_nu', 'F_dmf_hat'};       % inputs 1 to 6 of the position law
fcn = [s '/N16_pred'];
add_block('simulink/User-Defined Functions/MATLAB Function', fcn, 'Position', [700 -400 860 -60]);
ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', fcn);
assert(numel(ch) == 1, 'n16: chart of the inserted block not found.');
ch.Script = fileread(fullfile(repo_root(), 'rerun', 'p2_state_pred.m'));
ch.ChartUpdate = 'DISCRETE';  ch.SampleTime = '8e-3';
io = {'gd0', 'vd0', 'ad0', 'gc', 'nc', 'dmf', 'dlf', 'Fa', 'Fprev', 'gd', 'vd', 'ad', 'gp', 'vp', 'dm'};
for i = 1:numel(io), sz(ch, io{i}, '[3 1]'); end
sz(ch, 'prm', '[41 1]');
p = get_param(fcn, 'Ports');
assert(p(1) == 10 && p(2) == 6, 'n16: the inserted block has %d inputs and %d outputs.', p(1), p(2));
hold_ = @(nm, y) add_block('simulink/Discrete/Zero-Order Hold', [s '/' nm], 'SampleTime', '8e-3', 'Position', [560 y 590 y+20]);
for i = 1:6
    pc = get_param(b{1}, 'PortConnectivity');
    assert(strcmp(get_param(pc(i).SrcBlock, 'Name'), T{i}), 'n16: input %d of the position law is not %s.', i, T{i});
    delete_line(s, [T{i} '/1'], sprintf('Pos_Ctrl_9/%d', i));
    h = sprintf('N16_h%d', i);
    hold_(h, -420 + 34*i);
    add_line(s, [T{i} '/1'], [h '/1']);
    add_line(s, [h '/1'], sprintf('N16_pred/%d', i));
    add_line(s, sprintf('N16_pred/%d', i), sprintf('Pos_Ctrl_9/%d', i));
end
hold_('N16_h7', -182);  add_line(s, 'F_dlf_hat/1', 'N16_h7/1');  add_line(s, 'N16_h7/1', 'N16_pred/7');
from(s, 'N16_Fa', 'F_act', -148);
add_block('simulink/Discrete/Unit Delay', [s '/N16_d1'], 'InitialCondition', 'n16_f0', 'SampleTime', '1e-3', 'Position', [480 -148 510 -128]);
hold_('N16_h8', -148);
add_line(s, 'N16_Fa/1', 'N16_d1/1');  add_line(s, 'N16_d1/1', 'N16_h8/1');  add_line(s, 'N16_h8/1', 'N16_pred/8');
from(s, 'N16_Fc', 'Fcmd_c', -114);
add_block('simulink/Discrete/Unit Delay', [s '/N16_d2'], 'InitialCondition', 'n16_f0', 'SampleTime', '8e-3', 'Position', [560 -114 590 -94]);
add_line(s, 'N16_Fc/1', 'N16_d2/1');  add_line(s, 'N16_d2/1', 'N16_pred/9');
add_block('simulink/Sources/Constant', [s '/N16_prm'], 'Value', 'n16_prm', 'Position', [560 -80 620 -60]);
add_line(s, 'N16_prm/1', 'N16_pred/10');
end

function sz(ch, nm, a)
d = ch.find('-isa', 'Stateflow.Data', 'Name', nm);
assert(numel(d) == 1, 'n16: no single data object %s.', nm);
d.DataType = 'double';  d.Props.Array.Size = a;
end

function from(s, nm, tag, y)
add_block('simulink/Signal Routing/From', [s '/' nm], 'GotoTag', tag, 'Position', [380 y 450 y+20]);
end
