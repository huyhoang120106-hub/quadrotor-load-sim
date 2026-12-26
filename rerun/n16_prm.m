function prm = n16_prm(hx, hy, pol, w, m, Ts)
%N16_PRM  Parameter vector of p2_state_pred: exact discretisation at Ts and filter gain by Ackermann's formula.
%   pol = [a b]: two poles at exp(-a Ts) (position, velocity) and three at exp(-b Ts) (payload force) for (I - K C) Phi.
A = zeros(5);  A(1, 2) = 1;  A(2, 3:4) = 1;  A(4, 5) = w;  A(5, 4) = -w;
M = zeros(6);  M(1:5, 1:5) = A;  M(2, 6) = 1;
E = expm(M * Ts);  Phi = E(1:5, 1:5);  Gam = E(1:5, 6);
z = exp(-[pol(1) pol(1) pol(2) pol(2) pol(2)] * Ts);
c = poly(z);
O = zeros(5);  r = [1 0 0 0 0];
for i = 1:5, O(i, :) = r;  r = r * Phi; end
q = zeros(5);
for i = 1:6, q = q * Phi + c(i) * eye(5); end
Lp = q * (O \ [0; 0; 0; 0; 1]);
K = Phi \ Lp;
e = abs(eig(Phi - Lp * [1 0 0 0 0]));
assert(max(e) < 1 && max(e) < 1.01 * max(z), 'n16_prm: the poles were not placed');
prm = [1; hx; hy; w; m; Ts; Phi(:); Gam; K];
end
