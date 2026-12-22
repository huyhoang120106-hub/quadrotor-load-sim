function n6_report()
%N6_REPORT  Pooled error at the four horizons of n6_horizon_choice, per load.
for c = 1:5
    E = [];
    for s = 1:5
        Z = load(fullfile(repo_root(), 'results', 'n6', sprintf('n6_c%d_s%d.mat', c, s)));
        assert(all(Z.done), 'n6_report: load %d segment %d is not complete.', c, s);
        E(s, :) = Z.V;  %#ok<AGROW>
        if any(~isfinite(Z.V))
            fprintf('  load %d: %s left out (first %s at %.0f ms)\n', c, Z.f, Z.F{find(~isfinite(Z.V), 1)}, ...
                1000 * Z.tau(find(~isfinite(Z.V), 1)));
        end
    end
    ok = all(isfinite(E), 2);
    R = sqrt(mean(E(ok, :).^2, 1));
    fprintf('N6 m_L %.2f kg, L %.1f m, %d/5 segments: %s\n', Z.mp, Z.L, sum(ok), ...
        sprintf('%.0f ms %.5f (%+.1f %%)  ', [1000 * Z.tau; R; 100 * (R / R(1) - 1)]));
    fprintf('CSV %.2f,%.1f,%s\n', Z.mp, Z.L, strjoin(arrayfun(@(x) sprintf('%.6f', x), E.', 'UniformOutput', false), ','));
end
end
