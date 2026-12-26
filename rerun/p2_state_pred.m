function [gd, vd, ad, gp, vp, dm] = p2_state_pred(gd0, vd0, ad0, gc, nc, dmf, dlf, Fa, Fprev, prm)
%#codegen
%P2_STATE_PRED  Predictive extended state observer in front of the position law (N16; inserted in memory by n16_state_pred.m).
%
%  Runs at the position rate Ts. Per horizontal axis i, state x = [p; v; d; c; s] (position, velocity, constant and
%  harmonic part of the payload force per mass), d/dt p = v, d/dt v = u + d + c, d/dt c = w s, d/dt s = -w c, with the
%  known input u = (F + dlf)/m. The measured position is one sample old, so the filter estimates the state at t - Ts:
%  measurement update with the gain K, then one step with the applied force (trapezoid) to the next sample.
%  The state is then carried to t + h(i) with the commands already issued, each acting h(i) after its issue, the
%  disturbance through its model, and the wind force held. Reference, state and payload force all enter the law at t + h(i).
%  The vertical axis is passed through.
%  In   gd0, vd0, ad0  reference at t (circle about the origin, or constant)    gc, nc  measured position, velocity
%       dmf, dlf  payload estimate of the loop's observer, wind force estimate   Fa  force from the thrust command, 1 ms old
%       Fprev  force command issued one sample ago (before the tilt clamp)
%       prm  [mode; h(1:2); w; m; Ts; Phi(25); Gam(5); K(5)]; mode 0 passes everything through
gd = zeros(3,1);  vd = zeros(3,1);  ad = zeros(3,1);  gp = zeros(3,1);  vp = zeros(3,1);  dm = zeros(3,1);
gd(:) = gd0;  vd(:) = vd0;  ad(:) = ad0;  gp(:) = gc;  vp(:) = nc;  dm(:) = dmf;
NB = 24;
persistent X B F1 k
if isempty(k)
    X = zeros(5, 2);  B = zeros(3, NB);  F1 = zeros(3, 1);  k = 0;
end
if prm(1) < 0.5, return; end
w = prm(4);  m = prm(5);  Ts = prm(6);
Phi = reshape(prm(7:31), 5, 5);  Gam = prm(32:36);  K = prm(37:41);
u1 = clamp_tilt(Fprev);
if k == 0
    for j = 1:NB, B(:, j) = u1; end
    X(1, :) = gc(1:2).';  X(2, :) = nc(1:2).';
    F1(:) = Fa;
else
    for j = NB:-1:2, B(:, j) = B(:, j-1); end
    B(:, 1) = u1;
end
for i = 1:2
    h = prm(1 + i);
    x = X(:, i) + K * (gc(i) - X(1, i));                     % state at t - Ts
    p = x(1);  v = x(2);
    n = min(ceil((h + Ts) / Ts - 1e-9), NB);
    for j = n:-1:1                                           % command issued at t - j Ts acts on [h - j Ts, h - (j-1) Ts]
        a0 = max(h - j*Ts, -Ts);  a1 = h - (j-1)*Ts;
        dt = a1 - a0;
        if dt > 0
            tm = 0.5*(a0 + a1) + Ts;
            a = (B(i, j) + dlf(i))/m + x(3) + cos(w*tm)*x(4) + sin(w*tm)*x(5);
            p = p + v*dt + 0.5*a*dt*dt;
            v = v + a*dt;
        end
    end
    gp(i) = p;  vp(i) = v;
    dm(i) = m * (x(3) + cos(w*(h + Ts))*x(4) + sin(w*(h + Ts))*x(5));
    gd(i) =  cos(w*h)*gd0(i) + sin(w*h)/w*vd0(i);
    vd(i) = -w*sin(w*h)*gd0(i) + cos(w*h)*vd0(i);
    ad(i) =  cos(w*h)*ad0(i) - w*sin(w*h)*vd0(i);
    X(:, i) = Phi*x + Gam*((0.5*(F1(i) + Fa(i)) + dlf(i))/m);
end
F1(:) = Fa;
k = 1;
end

function F = clamp_tilt(F0)
% force that thrust_attitude_ref.m asks for after its tilt clamp (yaw 0)
F = zeros(3, 1);
fz = max(F0(3), 0.5);
th = atan2(F0(1), fz);
ph = atan2(-cos(th)*F0(2), fz);
th = min(max(th, -pi/6), pi/6);
ph = min(max(ph, -pi/6), pi/6);
F(1) = fz*tan(th);  F(2) = -fz*tan(ph)/cos(th);  F(3) = fz;
end
