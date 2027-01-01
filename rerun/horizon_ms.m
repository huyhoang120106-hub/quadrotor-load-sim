function [t, c0, c1] = horizon_ms(H, mL, L, sg, yb, tb)
%HORIZON_MS  The horizon of the payload prediction on a circle [ms]. One formula, with calculated or with measured coefficients.
%
%   R/p = c0 + c1 exp(j sg tau),     horizon = angle((1 - c0) / c1) / sg
%
%  R, p: components of the reference and of the measured position at the speed sg [rad/s]. The sum over the two axes of |R/p - 1|^2
%  is smallest there; 1 - c0 is the force that is needed and c1 the payload force that the observer holds, both over m C R.
%   t = horizon_ms(H, mL, L, sg)            c0 and c1 from the force balance. H: response of the force path of the two axes at sg,
%                                           mL payload [kg], L cable [m]
%   t = horizon_ms(ya, [], [], sg, yb, tb)  c0 and c1 from two flights: ya = R/p without prediction, yb = R/p at the horizon tb [ms]
s = 1i * sg;
if nargin < 5
    m = 1.121;  Kg = 12;  Kv = 8;  Ts = 0.008;  g = 9.81;  z = 0.05;            % vehicle, gains, position sample, swing damping
    w = sqrt(g / L);  q = w^2 + 2 * z * w * s;
    kd = -mL * s^2 * q / (s^2 + q);                                             % payload force on the vehicle over p
    Hp = exp(-s * Ts);  Hv = Hp * (1 - exp(-s * Ts)) / Ts;                      % measured position, its backward difference
    Hh = Hv * (1 - exp(-s * Ts)) / (s * Ts);                                    % held over a sample, as the observer receives it
    C = m * (Kg + Kv * s + s^2);
    c0 = ((m * s^2 - kd) * mean(1 ./ H(:)) + m * (Kg * Hp + Kv * Hv)) / C;
    c1 = (m * s * Hh - m * s^2 + kd) / C;
else
    c1 = (yb - H) / (exp(s * tb / 1000) - 1);  c0 = H - c1;
end
t = 1e3 * angle((1 - c0) / c1) / sg;
if t < 0, t = 0; end
end
