function P = n16_poles()
%N16_POLES  Observer poles of p2_state_pred [rad/s]: position and velocity (double), payload force (triple).
P = [2 2; 10 1; 30 1; 60 1; 120 1; 240 1];
end
