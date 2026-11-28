function step = buildFieldStep(day, cfg, p)
%BUILDFIELDSTEP  Field-work step: implement draft, motion resistance, slip, and engine power and torque (ASAE D497.7).
%
% Required in p:
%   dt_s, modeId, speedScale, and EITHER v_profile (vector, m/s) OR matFile + speedVarName + fieldMin
%   A_draft, B_draft, C_draft, width_m (width unit of the implement: m, tools, or rows), T_base_cm (1 if no depth term)
%   F_base, F_var_pct, T_var_pct, slip_base, slip_var_abs, B_n_base, B_n_var_pct
%   etaD, etaPTO, turn_len_s, v_turn, grade_base_pct, grade_limit_pct
%   w_slow, w_med, p_soft, soft_len, rngSeed
% Optional in p:
%   liftMask           logical vector, implement lifted (no draft), e.g. from a recorded implement up/down state
%   grade_profile_pct  vector, grade from map data (DEM/GPS) instead of the random signal
%   solveSlip          true: slip solved from the ASAE D497.7 traction equations, GT(s) - MR(s) = D
%   P_PTO_W            PTO power of the implement [W] (default 0)
%   hyd                implement hydraulic circuits, see hydraulicPower.m (default none)
%   P_accessory_W      tractor accessory power [W] (default p.Paux_field_W, or 0)
%   rpm_set, eng       engine speed set by the operator [rpm] and engine data, see engineTorque.m
%
% Power:  P_axle = (D + MR) v/(1-s),  P_db = D v,
%         P_eng  = (P_axle + max(F_in v_t, 0))/etaD + P_PTO/etaPTO + P_hyd + P_accessory
% All random variations can be switched off by setting their size to zero (deterministic duty cycle).

dt      = p.dt_s;

if isfield(p, 'v_profile') && ~isempty(p.v_profile)
    v_base  = p.speedScale * p.v_profile(:);
    N_field = numel(v_base);
else
    N_field = p.fieldMin * 60;
    if ~exist(p.matFile, 'file')
        error('Velocity profile not found: %s. Place your own profile (variable v, m/s) in profiles/, see profiles/README.md.', p.matFile);
    end
    data   = load(p.matFile);
    v_raw  = data.(p.speedVarName)(:);
    v_base = p.speedScale * v_raw;
end

% Base sequence + turns
turn_seg   = p.v_turn * ones(p.turn_len_s,1);
base_block = [v_base; turn_seg];
n_rep      = ceil(N_field / numel(base_block));

v_ground   = repmat(base_block, n_rep, 1);
v_ground   = v_ground(1:N_field);
a          = [0; diff(v_ground)]/dt;

% Headlands
base_mask = false(numel(base_block),1);
base_mask(end-p.turn_len_s+1:end) = true;
headmask  = repmat(base_mask, n_rep, 1);
headmask  = headmask(1:N_field);
if isfield(p, 'liftMask') && ~isempty(p.liftMask)
    headmask = headmask | logical(p.liftMask(:));
end

% Noise helpers
rng(p.rngSeed);
LP  = @(x,w) conv(x, ones(w,1)/w, 'same');

w_slow = p.w_slow;
w_med  = p.w_med;

% Grade variation
g_raw = LP(randn(N_field,1), w_slow);
g_raw = g_raw / max(1e-9, max(abs(g_raw)));
Grade_pct = p.grade_base_pct + p.grade_limit_pct * g_raw;
if isfield(p, 'grade_profile_pct') && ~isempty(p.grade_profile_pct)
    Grade_pct = p.grade_profile_pct(:);
end
Theta     = atan(Grade_pct/100);

% Depth variation
d_raw = LP(randn(N_field,1), w_med);
d_raw = d_raw / max(1e-9, max(abs(d_raw)));
T_cm  = p.T_base_cm .* (1 + p.T_var_pct .* d_raw);
T_cm  = max(0, T_cm);
T_cm(headmask) = 0;

% Slip variation
s_raw = LP(randn(N_field,1), w_med);
s_raw = s_raw / max(1e-9, max(abs(s_raw)));
s     = p.slip_base + p.slip_var_abs .* s_raw;

% Optional soft/spike events
p_soft   = p.p_soft;
soft_len = p.soft_len;
if p_soft > 0
    soft_mask = conv(double(rand(N_field,1) < p_soft), ...
                     ones(soft_len,1), 'same') > 0;
    if any(soft_mask)
        bump = 0.05 + (0.10-0.05)*rand(sum(soft_mask),1);
        sgn  = sign(s_raw(soft_mask)); sgn(sgn==0)=1;
        s(soft_mask) = s(soft_mask) + sgn .* bump;
    end
end

s = min(max(s, 0), 0.40);
s(headmask) = 0.02;

% Mobility number B_n
bn_raw = LP(randn(N_field,1), w_slow);
bn_raw = bn_raw / max(1e-9, max(abs(bn_raw)));
B_n    = p.B_n_base .* (1 + p.B_n_var_pct .* bn_raw);
B_n    = max(0.1, B_n);

% Soil factor F
f_raw = LP(randn(N_field,1), w_slow);
f_raw = f_raw / max(1e-9, max(abs(f_raw)));
F_soil = p.F_base .* (1 + p.F_var_pct .* f_raw);
F_soil = max(0, F_soil);

% Draft force (ASAE D497.7): S = ground speed (km/h)
S_kmh = v_ground * 3.6;
D     = F_soil .* (p.A_draft + p.B_draft.*S_kmh + p.C_draft.*(S_kmh.^2)) ...
        .* p.width_m .* T_cm;
D(headmask) = 0;

W      = cfg.mass_kg * cfg.g;
if isfield(p, 'solveSlip') && p.solveSlip
    ntr = (D + W.*sin(Theta)) ./ W;                       % net traction ratio incl. grade
    lo = zeros(N_field,1); hi = 0.5*ones(N_field,1);
    for it = 1:40
        m  = 0.5*(lo+hi);
        GTR = 0.88*(1-exp(-0.1*B_n)).*(1-exp(-7.5*m)) + 0.04;
        MRR = 1./B_n + 0.04 + 0.5*m./sqrt(B_n);
        f  = GTR - MRR - ntr;
        lo(f<0) = m(f<0); hi(f>=0) = m(f>=0);
    end
    s = 0.5*(lo+hi);
    s(v_ground < 0.05) = 0;
end

% Convert to theoretical/wheel speed
v_theor = v_ground ./ max(1e-6, (1 - s));

% Motion resistance & inertial force
MR     = W*((1./B_n) + 0.04 + 0.5*(s./sqrt(B_n))) + ...
         cfg.mass_kg*cfg.g.*sin(Theta);
m_eq   = cfg.k_rot * cfg.mass_kg;
F_inert= m_eq .* a;

% Power paths -------------------------------------------------------------------------------------------
P_db   = D .* v_ground;                                  % drawbar power (ground speed)
P_mr   = MR .* v_theor;
P_ax   = max((D + MR) .* v_theor, 0);                    % gross traction x wheel speed
P_acc  = max(F_inert .* v_theor, 0);
if isfield(p, 'P_PTO_W'), P_PTO = p.P_PTO_W * ones(N_field,1); else, P_PTO = zeros(N_field,1); end                    % real PTO load of the implement
TE     = P_db ./ max(P_ax, eps);

P_w    = P_mr + D .* v_theor;
if isfield(p, 'hyd'), P_hyd = hydraulicPower(p.hyd) * ones(N_field,1); else, P_hyd = zeros(N_field,1); end
if isfield(p, 'P_accessory_W'), P_accy = p.P_accessory_W * ones(N_field,1);
elseif isfield(p, 'Paux_field_W'), P_accy = p.Paux_field_W * ones(N_field,1);
else, P_accy = zeros(N_field,1); end
P_eng  = (P_ax + P_acc)./p.etaD + P_PTO./p.etaPTO + P_hyd + P_accy;

F_w    = MR + D + F_inert;

% Time
tL = (0:N_field-1)'*dt;
if isempty(day.t)
    tAbs = tL;
else
    tAbs = day.t(end) + dt + tL;
end

step.t_rel = tL;
step.t_abs = tAbs;
step.mode  = p.modeId*ones(N_field,1);

step.v     = v_theor;
step.Theta = Theta;
step.D     = D;
step.MR    = MR;
step.s     = s;
step.TE    = TE;
step.B_n   = B_n;
step.F_soil= F_soil;
step.T_cm  = T_cm;

step.P_PTO = P_PTO;
step.P_mr  = P_mr;
step.P_db  = P_db;
step.P_ax  = P_ax;
step.P_w   = P_w;
step.P_eng = P_eng;

step.F_w   = F_w;
step.P_hyd = P_hyd;  step.P_accy = P_accy;
if isfield(p, 'rpm_set') && isfield(p, 'eng')
    step.rpm = p.rpm_set(:) .* ones(N_field,1);
    step.torque_pct = engineTorque(P_eng, step.rpm, p.eng);
end
end
