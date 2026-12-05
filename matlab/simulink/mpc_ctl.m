function u = mpc_ctl(n_meas, n_ref, u_prev)
%#codegen
% Condensed-QP MPC for the JGA25-370 speed loop.
%
%   n_meas : measured shaft speed [rpm]
%   n_ref  : speed reference [rpm]
%   u_prev : previously applied duty (0..1) - used for the rate limit
%   u      : duty command [0..1]
%
% Plant model (Ts = 10 ms):
%   x1[k+1] = a*x1[k] + b*w[k-2],   w = u - u0
%   augmented state xs = [x1; w[k-1]; w[k-2]]
%
% Matrices are built once (persistent) from a, b, Np, Nc - no data files
% needed on the target.

% ---------------- parameters ----------------
A_PLANT = 0.97085;
B_PLANT = 1.73126;
U0      = 0.455;      % dead zone
WMAX    = 0.445;      % u_max - u0
DUMAX   = 0.04;       % duty rate limit per sample
NP      = 25;         % prediction horizon
NC      = 5;          % control horizon
R_MOVE  = 0.3;        % move weight
NITER   = 40;         % solver iterations (fixed -> deterministic)

persistent Phi Su H SuQ alpha Wp w1 w2 init
if isempty(init)
    % ---- impulse response of the augmented model ----
    % A = [a 0 b; 0 0 0; 0 1 0], B = [0;1;0], C = [1 0 0]
    Amat = [A_PLANT 0 B_PLANT; 0 0 0; 0 1 0];
    Bmat = [0; 1; 0];
    Cmat = [1 0 0];

    h = zeros(NP, 1);
    Ak = eye(3);
    for n = 0:NP-1
        h(n+1) = Cmat * Ak * Bmat;
        Ak = Ak * Amat;
    end

    % ---- free response: y_free = Phi * xs ----
    Phi = zeros(NP, 3);
    Ak = eye(3);
    for i = 1:NP
        Ak = Ak * Amat;
        Phi(i, :) = Cmat * Ak;
    end

    % ---- forced response, absolute moves held after NC ----
    Su = zeros(NP, NC);
    for i = 1:NP
        for m = 0:(i-1)
            j = min(m, NC-1);
            Su(i, j+1) = Su(i, j+1) + h(i - 1 - m + 1);
        end
    end

    H   = 2 * (Su' * Su + R_MOVE * eye(NC));
    SuQ = Su';
    % step size: 1 / Gershgorin upper bound of the largest eigenvalue
    % (eig is not supported by code generation)
    alpha = 1 / max(sum(abs(H), 2));

    Wp  = zeros(NC, 1);   % warm start
    w1  = 0.0;            % w[k-1]
    w2  = 0.0;            % w[k-2]
    init = true;
end

% ---------------- state ----------------
xs = [n_meas; w1; w2];

% ---------------- linear term ----------------
rvec  = n_ref * ones(NP, 1);
yfree = Phi * xs;
f     = 2 * SuQ * (yfree - rvec);

% ---------------- projected gradient ----------------
Wk = Wp;
for it = 1:NITER
    g  = H * Wk + f;
    Wk = Wk - alpha * g;
    Wk = min(WMAX, max(0.0, Wk));
end

% ---------------- rate limit and output ----------------
w_prev = max(0.0, min(WMAX, u_prev - U0));
wb = Wk(1);
wb = min(w_prev + DUMAX, max(w_prev - DUMAX, wb));
wb = min(WMAX, max(0.0, wb));
u  = wb + U0;

% ---------------- bookkeeping ----------------
Wp = [Wk(2:NC); Wk(NC)];
w2 = w1;
w1 = wb;
end
