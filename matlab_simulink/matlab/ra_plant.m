function dz = ra_plant(z, cmd, p)
% RA_PLANT  Simple planar dynamic model of the robotauto robot (for quick
% tests; Simscape is the full 3-D model). Same equations as the reference car's amr_plant.m,
% plus the two wheel angles so the encoders can be simulated.
%   z   = [X; Y; theta; v; w; intL; intR; qL; qR]
%   cmd = [v_cmd; w_cmd]
th = z(3); v = z(4); w = z(5);
% inverse kinematics: wanted wheel speeds
wL_ref = (cmd(1) - cmd(2)*p.B/2)/p.r;
wR_ref = (cmd(1) + cmd(2)*p.B/2)/p.r;
% forward kinematics inverted: actual wheel speeds (no slip)
wL = (v - w*p.B/2)/p.r;
wR = (v + w*p.B/2)/p.r;
% wheel PI with torque saturation and conditional-integration anti-windup
eL = wL_ref - wL;   eR = wR_ref - wR;
tL_raw = p.Kp_w*eL + p.Ki_w*z(6);
tR_raw = p.Kp_w*eR + p.Ki_w*z(7);
tauL = min(max(tL_raw, -p.tau_max), p.tau_max);
tauR = min(max(tR_raw, -p.tau_max), p.tau_max);
dIL = eL*(tauL == tL_raw);
dIR = eR*(tauR == tR_raw);
% Newton-Euler in the plane
FL = tauL/p.r;  FR = tauR/p.r;
Mr = p.mu_lat*p.m*p.g*(p.a/2)*tanh(w/0.05);
v_dot = (FL + FR - p.bv*v)/p.m;
w_dot = ((FR - FL)*p.B/2 - p.bw*w - Mr)/p.Iz;
dz = [v*cos(th); v*sin(th); w; v_dot; w_dot; dIL; dIR; wL; wR];
end
