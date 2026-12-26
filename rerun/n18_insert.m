function n18_insert()
%N18_INSERT  The insertion of n16_state_pred, as a file of its own. In memory only: p2_state_pred between the tags and inputs 1 to 6 of Pos_Ctrl_9, at the position rate.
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
