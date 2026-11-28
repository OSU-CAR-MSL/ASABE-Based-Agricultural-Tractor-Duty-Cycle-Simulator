function step = buildTransportStep(day, cfg, p)
%BUILDTRANSPORTSTEP Build a road/transport step from a speed profile.
%
% Parameters in p:
%   dt_s, modeId
%   matFile + speedVarName (or v_profile), speedScale
%   rho, CdA, Af, Crr_road
%   etaD, etaPTO, Paux_move_W
%   impl_mass_kg
%   gradeLimitPct, gradeBasePct, gradeScale, gradeFiltLen

dt = p.dt_s;

if isfield(p, 'v_profile') && ~isempty(p.v_profile)
    v_raw = p.v_profile(:);                   % speed profile passed directly [m/s]
else
    if ~exist(p.matFile, 'file')
        error('Velocity profile not found: %s. Place your own profile (variable v, m/s) in profiles/, see profiles/README.md.', p.matFile);
    end
    data  = load(p.matFile);
    v_raw = data.(p.speedVarName)(:);
end
v     = p.speedScale * v_raw;

N  = numel(v);
tL = (0:N-1)'*dt;
a  = [0; diff(v)]/dt;

m_total = cfg.mass_kg + p.impl_mass_kg;
m_eq    = cfg.k_rot * m_total;

% Grade synthesis
z  = conv(randn(N,1), ones(p.gradeFiltLen,1)/p.gradeFiltLen, 'same');
z  = z / max(1e-9, max(abs(z)));
Grade_pct = p.gradeBasePct + p.gradeLimitPct * p.gradeScale * z;
Theta     = atan(Grade_pct/100);

g      = cfg.g;
F_rr   = m_total*g*p.Crr_road .* cos(Theta);
F_aero = 0.5*p.rho * p.CdA .* p.Af .* (v.^2);
F_grade= m_total*g.*sin(Theta);
F_inert= m_eq .* a;

D     = zeros(N,1);
P_db  = D .* v;
P_ax  = zeros(N,1);

P_motion = (F_rr + F_grade + F_aero) .* v;
P_acc    = max(F_inert .* v, 0);

P_w      = P_motion + P_db;
P_PTO    = zeros(N,1);
P_eng    = (P_motion + P_ax + P_acc)./p.etaD + P_PTO./p.etaPTO + p.Paux_move_W;

MR       = F_rr + F_grade + F_aero;
F_w      = MR + D + F_inert;

% absolute time
if isempty(day.t)
    tAbs = tL;
else
    tAbs = day.t(end) + dt + tL;
end

step.t_rel = tL;
step.t_abs = tAbs;
step.mode  = p.modeId*ones(N,1);

step.v     = v;
step.Theta = Theta;
step.D     = D;
step.MR    = MR;
step.s     = zeros(N,1);
step.TE    = ones(N,1);
step.B_n   = cfg.B_n_base*ones(N,1);
step.F_soil= NaN(N,1);
step.T_cm  = zeros(N,1);

step.P_PTO = P_PTO;
step.P_mr  = P_motion;
step.P_db  = P_db;
step.P_ax  = P_ax;
step.P_w   = P_w;
step.P_eng = P_eng;

step.F_w   = F_w;
end
