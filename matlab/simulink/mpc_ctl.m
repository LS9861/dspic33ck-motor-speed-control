function u = mpc_ctl(n_meas, n_ref, u_prev)
%#codegen
% Condensed-QP MPC for the JGA25-370 speed loop, with an integral trim
% (offset-free MPC) - v2.1.
%
%   n_meas : measured shaft speed [rpm]
%   n_ref  : speed reference [rpm]
%   u_prev : previously applied duty (0..1) - used for the rate limit
%   u      : duty command [0..1]
%
% The MPC handles the transient using the model; the integral trim removes
% the steady-state offset caused by model mismatch (dead zone / gain change
% with speed), which the pure MPC of v2.0 could not do.

% ---------------- parameters ----------------
A_PLANT = 0.97085;
B_PLANT = 1.73126;
U0      = 0.455;      % dead zone
WMAX    = 0.445;      % u_max - u0
DUMAX   = 0.05;       % duty rate limit per sample
NP      = 25;
NC      = 5;
R_MOVE  = 0.05;       % move weight (was 0.3 - too sluggish)
NITER   = 40;

KI_TRIM = 0.03;       % integral trim gain [duty/(rpm*s)] - gentle, avoids ringing
TRIM_MAX = 0.05;      % anti-windup on the trim
TS      = 0.01;

persistent Phi Su H SuQ alpha Wp w1 w2 ierr init
if isempty(init)
    Amat = [A_PLANT 0 B_PLANT; 0 0 0; 0 1 0];
    Bmat = [0; 1; 0];
    Cmat = [1 0 0];

    h = zeros(NP, 1);
    Ak = eye(3);
    for n = 0:NP-1
        h(n+1) = Cmat * Ak * Bmat;
        Ak = Ak * Amat;
    end

    Phi = zeros(NP, 3);
    Ak = eye(3);
    for i = 1:NP
        Ak = Ak * Amat;
        Phi(i, :) = Cmat * Ak;
    end

    Su = zeros(NP, NC);
    for i = 1:NP
        for m = 0:(i-1)
            j = min(m, NC-1);
            Su(i, j+1) = Su(i, j+1) + h(i - 1 - m + 1);
        end
    end

    H   = 2 * (Su' * Su + R_MOVE * eye(NC));
    SuQ = Su';
    % step size: 1 / Gershgorin bound (eig is not codegen-supported)
    alpha = 1 / max(sum(abs(H), 2));

    Wp   = zeros(NC, 1);
    w1   = 0.0;
    w2   = 0.0;
    ierr = 0.0;
    init = true;
end

% ---------------- state and QP ----------------
xs = [n_meas; w1; w2];
rvec  = n_ref * ones(NP, 1);
yfree = Phi * xs;
f     = 2 * SuQ * (yfree - rvec);

Wk = Wp;
for it = 1:NITER
    g  = H * Wk + f;
    Wk = Wk - alpha * g;
    Wk = min(WMAX, max(0.0, Wk));
end

wb = Wk(1);
wb = min(WMAX, max(0.0, wb));

% ---------------- integral trim (offset-free) ----------------
if n_ref < 0.5 && n_meas < 0.5
    ierr = 0.0;                       % stopped: no wind-up
else
    ierr = ierr + KI_TRIM * (n_ref - n_meas) * TS;
    ierr = min(TRIM_MAX, max(-TRIM_MAX, ierr));
end

% ---------------- combine, rate limit, clamp ----------------
u_cmd = wb + U0 + ierr;
u_cmd = min(0.9, max(0.0, u_cmd));
u_cmd = min(u_prev + DUMAX, max(u_prev - DUMAX, u_cmd));
u     = u_cmd;

% ---------------- bookkeeping ----------------
w_applied = max(0.0, u - U0 - ierr);   % the part the MPC sees
w_applied = min(WMAX, w_applied);
Wp = [Wk(2:NC); Wk(NC)];
w2 = w1;
w1 = w_applied;
end
