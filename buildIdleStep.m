function step = buildIdleStep(day, cfg, p)
%BUILDIDLESTEP  Idle step: tractor standing, engine running.
% p.dt_s, p.min (duration, min), p.modeId (1)
% Engine power = tractor accessories + implement hydraulics, if p.P_accessory_W (and optional p.hyd) is given;
% otherwise the constant cfg.P_idle_kW (as in the earlier version).
% Optional: p.rpm_set and p.eng -> engine speed and torque % (engineTorque.m)
dt   = p.dt_s;
N    = round(p.min*60/dt);
tLoc = (0:N-1)' * dt;
if isempty(day.t), tAbs = tLoc; else, tAbs = day.t(end) + dt + tLoc; end

step.t_rel = tLoc;  step.t_abs = tAbs;  step.mode = p.modeId*ones(N,1);
step.v = zeros(N,1); step.Theta = zeros(N,1); step.D = zeros(N,1); step.MR = zeros(N,1);
step.s = zeros(N,1); step.TE = ones(N,1); step.B_n = cfg.B_n_base*ones(N,1); step.F_soil = NaN(N,1);
step.T_cm = zeros(N,1);
step.P_PTO = zeros(N,1); step.P_mr = zeros(N,1); step.P_db = zeros(N,1); step.P_ax = zeros(N,1); step.P_w = zeros(N,1);
if isfield(p, 'P_accessory_W')
    if isfield(p, 'hyd'), Ph = hydraulicPower(p.hyd); else, Ph = 0; end
    step.P_hyd  = Ph * ones(N,1);
    step.P_accy = p.P_accessory_W * ones(N,1);
else
    step.P_hyd  = zeros(N,1);
    step.P_accy = cfg.P_idle_kW*1000 * ones(N,1);
end
step.P_eng = step.P_hyd + step.P_accy;
step.F_w   = zeros(N,1);
if isfield(p, 'rpm_set') && isfield(p, 'eng')
    step.rpm = p.rpm_set * ones(N,1);
    step.torque_pct = engineTorque(step.P_eng, step.rpm, p.eng);
end
end
