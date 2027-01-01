function n38_spike_check(g)
%N38_SPIKE_CHECK  The procedure of n37_one_flight on the segment with recorded anemometer spikes, with the check of the wind signal.
%
%   n38_spike_check(1)         % condition 1..6 of n37_one_flight, segment expl_t150_i0290 (line 19 of s40.txt)
%
%  In n37_one_flight the controller received the recorded spikes, and the vehicle was lost at five of the six conditions. Here the measured
%  wind passes the check of n23_spikes first: a sample that lies more than 3 m/s from the median of the last 21 samples (1 s) is replaced by
%  that median. The wind on the bodies is unchanged and keeps the spikes.
f = fullfile('seg600', 'wind_expl_t150_i0290.mat');
S = load(f);  p = double(S.w_meas);
w = check(p, 21, 3);
fprintf('N37 K | checked samples %d of %d | largest change %.2f m/s\n', nnz(any(w ~= p, 2)), size(p, 1), max(sqrt(sum((w - p).^2, 2))));
S.w_meas = w;
save(f, '-struct', 'S');
n37_one_flight('s40', g, 19, 40);
end

function w = check(p, n, h)
m = movmedian([repmat(p(1, :), n - 1, 1); p], [n - 1, 0], 1);
m = m(n:end, :);
b = sqrt(sum((p(:, 1:2) - m(:, 1:2)).^2, 2)) > h;
w = p;  w(b, :) = m(b, :);
end
