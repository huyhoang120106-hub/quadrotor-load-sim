function n11_drag_ratio(shard, nsh)
%N11_DRAG_RATIO  Identify the drag ratio of payload and vehicle from the observer, in hover.
%
%   n11_drag_ratio(3, 12)        % shard 3 of 12 of the 43 segments in s40hover.txt; shard 1 also flies constant wind
%
%  PA in hover without payload prediction and without the payload-drag factor (Khat = 0); plant with K = 0.3, 0.5, 0.8.
%  Khat = <mean payload estimate, mean wind feed-forward> / |mean wind feed-forward|^2, horizontal components, means over a
%  window: 60 s (20-80, 80-140, 140-200 s), 20 s (nine from 20 s) and 180 s (20-200 s). Sensor noise on.
%  Printed per flight: Khat per window, tilt clamp share, mean feed-forward force. Resumes from results/n11.
c = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', 's40hover.txt')), sprintf('\r'), '')), sprintf('\n'))';
assert(numel(c) == 43, 'n11: segment list.');
F = c(shard:nsh:end);
if shard == 1, F = [{'const 3'; 'const 5'; 'const 8'}; F]; end
out = fullfile(repo_root(), 'results', 'n11');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n11_%02d.mat', shard));
Ks = [0.3 0.5 0.8];  E = [20 80 140 200];  e = 20:20:200;
res = cell(numel(F), 3);
if exist(fn, 'file') == 2, Z = load(fn); res = Z.res; end
for i = 1:numel(F)
    for j = 1:3
        if ~isempty(res{i, j}), continue; end
        tc = tic;
        f = F{i};
        if strncmp(f, 'const', 5), f = const_file(str2double(f(7:end))); end
        evalc('evalin(''base'', ''init_MOBADC_params'')');
        C = op_set('Hover');
        im = {'DoWAxis', im_oracle_axis(C.traj_type, C.traj_par, C.w_traj, 1.0)};
        [R, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, ...
            'PayloadWind', Ks(j), 'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, ...
            'Cond', 'Hover', 'L', 1.0, 'MP', 0.5, im{:}, 'TauPred', 0, 'TauPrev', 0);
        try, Simulink.sdi.clear; catch, end
        m = M.g_psens;  r = struct('flag', '', 'k60', nan(1, 3), 'k20', nan(1, 9), 'k180', NaN, 'clamp', NaN, 'ff', NaN, 'err', NaN);
        if isfield(m, 'crashed') && m.crashed, r.flag = 'crash';
        elseif m.diverged, r.flag = 'diverged';
        elseif m.p2.phys_div, r.flag = 'phys_div';
        else
            g = R.g_psens;  t = g.t;  a = g.dmh(:, 1:2);  b = g.dh(:, 1:2);
            assert(size(a, 1) == numel(t) && size(b, 1) == numel(t), 'n11: log lengths.');
            k = @(p, q) sum(mean(a(t >= p & t < q, :)) .* mean(b(t >= p & t < q, :))) / sum(mean(b(t >= p & t < q, :)).^2);
            r.k60 = arrayfun(@(n) k(E(n), E(n+1)), 1:3);
            r.k20 = arrayfun(@(n) k(e(n), e(n+1)), 1:9);
            r.k180 = k(20, 200.5);
            r.clamp = m.p2.tilt_sat_frac_stat;  r.ff = norm(mean(b(t >= 20, :)));  r.err = m.mean;
        end
        res{i, j} = r;
        save(fn, 'F', 'Ks', 'res');
        nm = F{i};  if ~strncmp(nm, 'const', 5), nm = nm(6:end-4); end
        fprintf('N11 | %-15s | K %.1f | k60%s | k180 %.4f | k20%s | clamp %.4f | ff %.4f | err %.5f | %s (%.0f s)\n', nm, ...
            Ks(j), sprintf(' %.4f', r.k60), r.k180, sprintf(' %.3f', r.k20), r.clamp, r.ff, r.err, r.flag, toc(tc));
    end
end
end

function f = const_file(U)
S = struct();
S.fs = 20;  S.plant_fs = 20;  S.t = (0:0.05:201)';  S.t_plant = S.t;
w = zeros(numel(S.t), 3);  w(:, 1) = U;
S.w_true = w;  S.w_meas = w;  S.w_plant = w;
S.sensor_noise = 0;  S.sensor_bias = 0;  S.source = 'synthetic';  S.wind_type = 0;  S.index = 0;  S.seed = 0;
S.mean_dir_deg = 0;  S.rotated = 0;  S.duration_s = 201;
S.tau_ms = 150;  S.window_s = 30;  S.t_valid_from = 30;  S.skill_check = 0;           % the wind prediction is not used
S.t_pred = S.t(S.t >= 30 - 1e-9);  S.w_hat = zeros(numel(S.t_pred), 3);  S.w_hat(:, 1) = U;
f = fullfile(tempdir, 'n11wind_i0001.mat');
save(f, '-struct', 'S');
end
