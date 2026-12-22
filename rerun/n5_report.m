function n5_report()
%N5_REPORT  Pooled error by horizon and tau* per payload mass, from the files of n5_horizon_mass.
for mp = [0.25 0.5 0.65]
    E = [];
    for s = 1:5
        Z = load(fullfile(repo_root(), 'results', 'n5', sprintf('n5_mp%03d_s%d.mat', round(100 * mp), s)));
        assert(all(Z.done), 'n5_report: mp %.2f segment %d is not complete.', mp, s);
        E(s, :) = Z.V;  %#ok<AGROW>
        if any(~isfinite(Z.V))
            fprintf('  mp %.2f: %s left out (first %s at %.0f ms)\n', mp, Z.f, Z.F{find(~isfinite(Z.V), 1)}, ...
                1000 * Z.tau(find(~isfinite(Z.V), 1)));
        end
    end
    ok = all(isfinite(E), 2);
    R = sqrt(mean(E(ok, :).^2, 1));
    [r, k] = min(R);
    fprintf('N5 mp %.2f kg: %d/5 segments, tau* = %.0f ms (%.5f m), at 0 %.5f m\n', mp, sum(ok), 1000 * Z.tau(k), r, R(1));
    fprintf('    %s\n', sprintf('%.0f:%.5f ', [1000 * Z.tau; R]));
end
end
