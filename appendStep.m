function day = appendStep(day, step)
%APPENDSTEP Concatenate a step's signals to the full-day struct.

day.t     = [day.t;     step.t_abs];
day.v     = [day.v;     step.v];
day.mode  = [day.mode;  step.mode];

day.F_w   = [day.F_w;   step.F_w];
day.MR    = [day.MR;    step.MR];
day.D     = [day.D;     step.D];
day.Theta = [day.Theta; step.Theta];
day.s     = [day.s;     step.s];
day.TE    = [day.TE;    step.TE];
day.B_n   = [day.B_n;   step.B_n];
day.F_soil= [day.F_soil;step.F_soil];
day.T_cm  = [day.T_cm;  step.T_cm];

day.P_w   = [day.P_w;   step.P_w];
day.P_mr  = [day.P_mr;  step.P_mr];
day.P_db  = [day.P_db;  step.P_db];
day.P_ax  = [day.P_ax;  step.P_ax];
day.P_PTO = [day.P_PTO; step.P_PTO];
day.P_eng = [day.P_eng; step.P_eng];

% optional signals (implement hydraulics, accessories, engine speed and torque); NaN when a step has none
n = numel(step.t_abs);
extra = {'P_hyd', 'P_accy', 'rpm', 'torque_pct'};
for j = 1:numel(extra)
    if ~isfield(day, extra{j}), day.(extra{j}) = NaN(numel(day.t) - n, 1); end
    if isfield(step, extra{j}), day.(extra{j}) = [day.(extra{j}); step.(extra{j})(:)];
    else, day.(extra{j}) = [day.(extra{j}); NaN(n, 1)]; end
end
end
