function q = n12_terms(t, D, xh, A, B, tau, sig, t0, laps)
%N12_TERMS  Errors of the estimate B*xh of the force D, now and tau ahead. One DC and one harmonic mode per axis.
%
%  t   uniform grid, 400 samples per lap, from half a lap before t0 to half a lap + tau after the end
%  D   force [N], xh estimated exosystem state, both on t; A, B exosystem; sig frequency [rad/s]; laps evaluated from t0
%  True state xi(t): mean and component at sig of D over one lap centred at t.
%  a0 = |B(xi - xh)|, a1 = |B*expm(A*tau)*(xi - xh)|; e0 = |D(t) - B*xh|, e1 = |D(t+tau) - B*expm(A*tau)*xh|,
%  eL = |D(t+tau) - B*xh|. RMS over the evaluated time, maxima a0max and a1max, share of time with a1 > a0 per axis.
h = t(2) - t(1);  N = 400;
assert(abs(N * h - 2 * pi / sig) < 1e-9, 'n12_terms: 400 samples per lap expected.');
k = [0.5; ones(N - 1, 1); 0.5] / N;                      % trapezoidal mean over one lap, centred
nx = size(D, 2);  xi = zeros(numel(t), 3 * nx);
E = exp(-1i * sig * t);
for i = 1:nx
    m = conv(D(:, i), k, 'same');
    c = 2 * conv(D(:, i) .* E, k, 'same') .* conj(E);    % c(t) e^{j sig t}
    xi(:, 3*i-2:3*i) = [m, real(c), -imag(c)];           % DC; xi1, xi2 with xi1' = sig xi2
end
s = find(t >= t0 - 1e-9 & t < t0 + laps * 2 * pi / sig - 1e-9);
assert(s(1) > N/2 && s(end) + N/2 <= numel(t), 'n12_terms: grid too short.');
Q = B * expm(A * tau);
F = interp1(t, D, t(s) + tau, 'linear');
d = xi(s, :) - xh(s, :);
v0 = d * B';  v1 = d * Q';
mag = @(v) sqrt(sum(v.^2, 2));  rms_ = @(v) sqrt(mean(sum(v.^2, 2)));
q = struct('a0', rms_(v0), 'a1', rms_(v1), 'a0max', max(mag(v0)), 'a1max', max(mag(v1)), 'e0', rms_(D(s, :) - xh(s, :) * B'), ...
    'e1', rms_(F - xh(s, :) * Q'), 'eL', rms_(F - xh(s, :) * B'), 'share', mean(abs(v1) > abs(v0), 1));
end
