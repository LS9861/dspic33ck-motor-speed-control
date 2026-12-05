function u = mpc_ctl(n_meas, n_ref, u_prev)
%#codegen
% Condensed-QP MPC for the JGA25-370 speed loop, offset-free, with a
% MOTOR CURRENT CONSTRAINT (v2.3).
%
%   n_meas : measured shaft speed [rpm]
%   n_ref  : speed reference [rpm]
%   u_prev : previously applied duty (0..1)
%   u      : duty command [0..1]
%
% Current model (from the measured steady-state data):
%   i ~= (duty*V_BUS - V_DROP - Ke*w) / R_WIND
%   with R_WIND ~ 90 ohm, V_DROP ~ 1.5 V (L298N); Ke is negligible here.
%
% The constraint i <= I_MAX becomes a duty cap
%   duty <= (I_MAX*R_WIND + V_DROP) / V_BUS
% which is placed INSIDE the QP, so the optimizer plans the approach knowing
% it can never exceed the current limit.

% ---------------- parameters ----------------
A_PLANT = 0.97382;
B_PLANT = 1.65916;
U0      = 0.475;      % dead zone (re-identified with the low-speed band)
UMIN    = 0.475;
UMAX    = 0.900;
DUMAX   = 0.05;       % duty rate limit per sample
NP      = 25;
NC      = 5;
R_MOVE  = 0.05;
NITER   = 40;

KI_TRIM = 0.03;       % integral trim gain [duty/(rpm*s)]
TRIM_MAX = 0.05;      % anti-windup on the trim
TS      = 0.01;

% ---- current constraint ----
I_MAX   = 0.500;      % A, constraint disabled for the final comparison
R_WIND  = 90.0;       % ohm (winding + L298N equivalent)
V_DROP  = 1.5;        % V, L298N drop
V_BUS   = 12.0;       % V, measured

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
    alpha = 1 / max(sum(abs(H), 2));   % Gershgorin bound (eig not codegen)

    Wp   = zeros(NC, 1);
    w1   = 0.0;
    w2   = 0.0;
    ierr = 0.0;
    init = true;
end

% ---------------- current-constrained duty cap ----------------
d_cap = (I_MAX * R_WIND + V_DROP) / V_BUS;
d_cap = min(UMAX, max(UMIN, d_cap));
w_dyn = max(0.0, d_cap - U0);          % upper bound for the MPC move

% ---------------- QP ----------------
xs = [n_meas; w1; w2];
rvec  = n_ref * ones(NP, 1);
yfree = Phi * xs;
f     = 2 * SuQ * (yfree - rvec);

Wk = Wp;
for it = 1:NITER
    g  = H * Wk + f;
    Wk = Wk - alpha * g;
    Wk = min(w_dyn, max(0.0, Wk));     % box including the current constraint
end

wb = min(w_dyn, max(0.0, Wk(1)));

% ---------------- integral trim ----------------
if n_ref < 0.5 && n_meas < 0.5
    ierr = 0.0;
else
    ierr = ierr + KI_TRIM * (n_ref - n_meas) * TS;
    ierr = min(TRIM_MAX, max(-TRIM_MAX, ierr));
end

% ---------------- combine, constrain, rate limit ----------------
u_cmd = wb + U0 + ierr;
u_cmd = min(d_cap, max(0.0, u_cmd));   % honour the current constraint
u_cmd = min(u_prev + DUMAX, max(u_prev - DUMAX, u_cmd));
u     = min(UMAX, max(0.0, u_cmd));

% anti-windup: do not integrate while the current cap is active
if u >= d_cap - 1e-6 && (n_ref - n_meas) > 0
    ierr = ierr - KI_TRIM * (n_ref - n_meas) * TS;
end

% ---------------- bookkeeping ----------------
w_applied = max(0.0, u - U0 - ierr);
w_applied = min(w_dyn, w_applied);
Wp = [Wk(2:NC); Wk(NC)];
w2 = w1;
w1 = w_applied;
end
