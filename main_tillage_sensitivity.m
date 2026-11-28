%% TILLAGE SENSITIVITY — chisel plowing, baseline + six one-at-a-time cases (ASABE AIM 2026 paper, Table 3)
% Baseline single field operation (same schedule as the paper): idle 20 min, transport, idle 5 min,
% chisel plowing 120 min, idle 60 min. Six cases change one parameter each. All noise OFF.
% Chisel plow with 10 cm twisted shovels (A = 123, B = 7.3, C = 0), width 5.49, depth 15 cm, F = 1.0, slip 20 %,
% Bn = 80, flat field and road. Tractor: 14 t, driveline efficiency 0.71, accessories 14.5 kW (planter validation).
% Output: results/sensitivity_results.csv
clc; clear;
here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
outDir = fullfile(here, 'results'); if ~exist(outDir, 'dir'), mkdir(outDir); end

% ---- validated tractor (main_planter.m) ----
cfg.g = 9.81; cfg.mass_kg = 14000; cfg.k_rot = 1.10; cfg.B_n_base = 80;
P_acc = 14.5e3;                 % tractor accessories [W] (no implement hydraulics for the chisel plow)
etaD  = 0.71;                   % driveline efficiency engine -> axle
noHyd.flowPct = 0; noHyd.Q_valve_rated_lpm = 113.6; noHyd.dp_bar = 66; noHyd.eta_pump = 0.85;
eng.T_ref_Nm = 1850; eng.fric_rpm = [900 1922]; eng.fric_pct = [5 8];

pf = fullfile(here, 'profiles', 'Field_work_vehicle_speed.mat');
if ~exist(pf, 'file'), error('Velocity profile not found: %s. See profiles/README.md.', pf); end
P = load(pf);          % one pass, ground speed [m/s]
vblock = [P.v(:); 0.7*ones(30,1)];                                            % + 30 s headland turn at 0.7 m/s
lblock = [zeros(numel(P.v),1); ones(30,1)];                                   % implement lifted in the turn
Nf = 120*60; rep = ceil(Nf/numel(vblock));
vF = repmat(vblock, rep, 1); vF = vF(1:Nf); lF = repmat(lblock, rep, 1); lF = lF(1:Nf);

% ---- baseline parameters ----
F0.dt_s = 1; F0.modeId = 3; F0.speedScale = 1.0;
F0.A_draft = 123; F0.B_draft = 7.3; F0.C_draft = 0; F0.width_m = 5.49;
F0.T_base_cm = 15; F0.T_var_pct = 0; F0.F_base = 1.0; F0.F_var_pct = 0; F0.soil_class = 'tilled';
F0.slip_base = 0.20; F0.slip_var_abs = 0; F0.solveSlip = false;
F0.B_n_base = 80; F0.B_n_var_pct = 0;
F0.etaD = etaD; F0.etaPTO = 1.0; F0.P_PTO_W = 0; F0.Paux_field_W = 0; F0.P_accessory_W = P_acc; F0.hyd = noHyd;
F0.turn_len_s = 0; F0.v_turn = 0.7; F0.grade_base_pct = 0; F0.grade_limit_pct = 0;
F0.w_slow = 61; F0.w_med = 31; F0.p_soft = 0; F0.soft_len = 12; F0.rngSeed = 42;
F0.liftMask = lF; F0.grade_profile_pct = zeros(Nf,1);

T0.dt_s = 1; T0.modeId = 2; T0.matFile = fullfile(here, 'profiles', 'Transportation_vehicle_speed.mat');
T0.speedVarName = 'v'; T0.speedScale = 1.0;
T0.rho = 1.2; T0.CdA = 1.8; T0.Af = 11.2; T0.Crr_road = 0.012; T0.etaD = etaD; T0.etaPTO = 1.0;
T0.Paux_move_W = P_acc; T0.impl_mass_kg = 0;
T0.gradeLimitPct = 0; T0.gradeBasePct = 0; T0.gradeScale = 0.7; T0.gradeFiltLen = 61;

I0.dt_s = 1; I0.modeId = 1; I0.P_accessory_W = P_acc; I0.hyd = noHyd; I0.eng = eng; I0.rpm_set = 900;

cases = {'Baseline', 'Velocity +10%', 'Grade 6%', 'Depth +10%', 'Slip 50%', 'Bn -40%', 'Fi = 0.83'};
fid = fopen(fullfile(outDir, 'sensitivity_results.csv'), 'w');
fprintf(fid, 'case,mode,P_eng_kW,P_mr_kW,P_db_kW,P_axle_kW,P_acc_kW,P_eng_max_kW,v_wheel_mps,TE\n');
for c = 1:numel(cases)
    F = F0; T = T0;
    switch cases{c}
        case 'Velocity +10%', F.speedScale = 1.1; T.speedScale = 1.1;
        case 'Grade 6%',      F.grade_profile_pct = 6*ones(Nf,1); T.gradeBasePct = 6;
        case 'Depth +10%',    F.T_base_cm = 16.5;
        case 'Slip 50%',      F.slip_base = 0.50;
        case 'Bn -40%',       F.B_n_base = 48;
        case 'Fi = 0.83',     F.F_base = 0.83;
    end
    F.v_profile = vF;
    day = initDay();
    p = I0; p.min = 20; day = appendStep(day, buildIdleStep(day, cfg, p));
    st = buildTransportStep(day, cfg, T); day = appendStep(day, st);
    p = I0; p.min = 5;  day = appendStep(day, buildIdleStep(day, cfg, p));
    st = buildFieldStep(day, cfg, F); st.rpm = NaN(Nf,1); st.torque_pct = NaN(Nf,1);
    day = appendStep(day, st);
    p = I0; p.min = 60; day = appendStep(day, buildIdleStep(day, cfg, p));
    for md = 1:3
        k = day.mode == md;
        Pmr = day.MR(k) .* day.v(k);
        if md == 3, Pdb = day.D(k) .* day.v(k) .* (1 - day.s(k)); else, Pdb = zeros(sum(k),1); end
        fprintf(fid, '%s,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f\n', cases{c}, md, mean(day.P_eng(k))/1e3, mean(Pmr)/1e3, ...
            mean(Pdb)/1e3, mean(day.P_ax(k))/1e3, mean(day.P_accy(k))/1e3, max(day.P_eng(k))/1e3, mean(day.v(k)), ...
            sum(Pdb)/max(sum(day.P_ax(k)), eps));
    end
    if c == 1, save('-v7', fullfile(outDir, 'baseline_day.mat'), 'day'); end
end
fclose(fid); disp('done');
