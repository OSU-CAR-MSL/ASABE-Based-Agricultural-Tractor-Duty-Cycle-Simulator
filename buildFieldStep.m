function step = buildFieldStep(day, cfg, p)
%BUILDFIELDSTEP Build a field-work step with tillage, slip, TE, etc.
%
% Required in p:
%   dt_s, modeId, fieldMin
%   matFile, speedVarName, speedScale
%   A_draft, B_draft, C_draft, width_m
%   F_base, F_var_pct, T_base_cm, T_var_pct, soil_class
%   slip_base, slip_var_abs, B_n_base, B_n_var_pct
%   etaD, etaPTO, Paux_field_W
%   turn_len_s, v_turn
%   grade_base_pct, grade_limit_pct
%   w_slow, w_med, p_soft, soft_len, rngSeed

dt      = p.dt_s;
N_field = p.fieldMin * 60;

data   = load(p.matFile);
v_raw  = data.(p.speedVarName)(:);
v_base = p.speedScale * v_raw;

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

% Noise helpers
rng(p.rngSeed);
LP  = @(x,w) conv(x, ones(w,1)/w, 'same');

w_slow = p.w_slow;
w_med  = p.w_med;

% Grade variation
g_raw = LP(randn(N_field,1), w_slow);
g_raw = g_raw / max(1e-9, max(abs(g_raw)));
Grade_pct = p.grade_base_pct + p.grade_limit_pct * g_raw;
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

% Tractive efficiency (external function)
TE = tractive_efficiency_Bn(B_n, s) / 100;

% Convert to theoretical/wheel speed
v_theor = v_ground ./ max(1e-6, (1 - s));

% Draft force (ASABE style)
S_kmh = v_theor * 3.6;
D     = F_soil .* (p.A_draft + p.B_draft.*S_kmh + p.C_draft.*(S_kmh.^2)) ...
        .* p.width_m .* T_cm;
D(headmask) = 0;

% Motion resistance & inertial force
W      = cfg.mass_kg * cfg.g;
MR     = W*((1./B_n) + 0.04 + 0.5*(s./sqrt(B_n))) + ...
         cfg.mass_kg*cfg.g.*sin(Theta);
m_eq   = cfg.k_rot * cfg.mass_kg;
F_inert= m_eq .* a;

% Power paths
P_db   = D .* v_theor;
P_ax   = P_db ./ max(TE, eps);
P_mr   = MR .* v_theor;
P_acc  = max(F_inert .* v_theor, 0);
P_PTO  = (1-TE).*P_db;

P_w    = P_mr + P_db;
P_eng  = (P_mr + P_ax + P_acc)./p.etaD + P_PTO./p.etaPTO + p.Paux_field_W;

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
end
