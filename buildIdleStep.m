function step = buildIdleStep(day, cfg, p)
%BUILDIDLESTEP Build an idle block.
% p.dt_s   – timestep [s]
% p.min    – duration [min]
% p.modeId – mode code (1 = idle)

dt   = p.dt_s;
N    = round(p.min*60/dt);
tLoc = (0:N-1)' * dt;

% absolute time
if isempty(day.t)
    tAbs = tLoc;
else
    tAbs = day.t(end) + dt + tLoc;
end

v    = zeros(N,1);
Theta= zeros(N,1);
D    = zeros(N,1);
MR   = zeros(N,1);
s    = zeros(N,1);
TE   = ones(N,1);
B_n  = cfg.B_n_base * ones(N,1);
F_soil = NaN(N,1);
T_cm = zeros(N,1);

P_PTO = zeros(N,1);
P_mr  = zeros(N,1);
P_db  = zeros(N,1);
P_ax  = zeros(N,1);
P_w   = zeros(N,1);
P_eng = cfg.P_idle_kW*1000*ones(N,1);

step.t_rel = tLoc;
step.t_abs = tAbs;
step.mode  = p.modeId*ones(N,1);

step.v     = v;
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

step.F_w   = zeros(N,1);
end
