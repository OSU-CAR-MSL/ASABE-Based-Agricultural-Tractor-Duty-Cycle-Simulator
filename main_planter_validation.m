%% PLANTER DUTY CYCLE — validation against recorded data (ASABE AIM 2026 paper)
% Builds the planter working day of each field from the ASAE D497 physics with FIXED parameters.
% Nothing is fitted in this file. Every value is listed below with its source.
% Inputs per field (the scenario): the logged velocity profile, planter up/down, grade and the operator's
% engine speed settings (data/<FIELD>_sim_inputs.csv, written by prep_inputs.py).
% The recorded data are not part of this repository. Put one CSV per field in data/ with the columns
%   t_s, v_mps, grade_pct, planter_down, rpm_setting, ...   (header row; extra columns are ignored)
% Output: results/<FIELD>_main_planter.csv
clc; clear;
here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
outDir = fullfile(here, 'results'); if ~exist(outDir, 'dir'), mkdir(outDir); end

%% ------------------------- TRACTOR ------------------------------
cfg.g        = 9.81;
cfg.mass_kg  = 14000;      % [kg] tractor + ballast (textbook.py assumption)
cfg.k_rot    = 1.10;       % [-] rotating inertia factor (main.m)
cfg.B_n_base = 40;         % [-] tilled soil, ASAE D497

%% ------------------------- ENGINE -------------------------------
eng.T_ref_Nm = 1850;                                   % [Nm] reference torque (published peak, closest model)
eng.fric_rpm = [900  1178 1476 1611 1798 1922];        % [rpm] engine nominal friction torque, J1939 SPN 514
eng.fric_pct = [5.0  5.0  6.2  7.0  7.3  8.0];         % [%]   (broadcast by this engine)

%% ------------------------- HYDRAULICS AND ACCESSORIES -----------
hyd.flowPct           = [48 67];  % [%] ISO 11783 aux valve 2 and 3 flow settings while planting (operator setting)
hyd.Q_valve_rated_lpm = 113.6;    % [L/min] rated remote valve flow (30 gpm)  -- ASSUMED, replace with tractor spec
hyd.dp_bar            = 66;       % [bar] circuit pressure  -- taken from the recorded data (standstill test); assume for other planters
hyd.eta_pump          = 0.85;     % [-] pump efficiency (typical)
P_accessory_W         = 14.5e3;   % [W] tractor accessories (cooling fan, alternator, charge pump): taken from the recorded
                                  %     data (standstill, planter hydraulics off); assume from the tractor specification otherwise

%% ------------------------- PLANTER (ASAE D497) ------------------
pF.dt_s = 1.0; pF.modeId = 3; pF.speedScale = 1.0;
pF.A_draft = 900; pF.B_draft = 0; pF.C_draft = 0;   % [N/row] row crop planter, drawn, seeding only
pF.width_m = 16;                                    % width unit = rows
pF.T_base_cm = 1; pF.T_var_pct = 0;                 % no depth term for planters
pF.F_base = 1.0; pF.F_var_pct = 0; pF.soil_class = 'tilled';      % F = 1 for planters in all soils; no random variation
pF.slip_base = 0.05; pF.slip_var_abs = 0;           % not used: slip is solved (solveSlip)
pF.solveSlip = true;
pF.B_n_base = 40; pF.B_n_var_pct = 0;               % no random variation (validation run)
pF.etaD = 0.71;                                     % [-] driveline efficiency engine -> axle (taken from the recorded data)
pF.etaPTO = 1.0; pF.P_PTO_W = 0;                    % no PTO on this planter
pF.Paux_field_W = 0;
pF.P_accessory_W = P_accessory_W; pF.hyd = hyd; pF.eng = eng;
pF.turn_len_s = 0; pF.v_turn = 0.7;                 % turns come from the velocity profile
pF.grade_base_pct = 0; pF.grade_limit_pct = 1;      % not used when the grade profile is given
pF.w_slow = 61; pF.w_med = 31; pF.p_soft = 0; pF.soft_len = 12; pF.rngSeed = 42;

pI.dt_s = 1.0; pI.modeId = 1; pI.P_accessory_W = P_accessory_W; pI.hyd = hyd; pI.eng = eng;

fprintf('Hydraulic power %.1f kW, accessories %.1f kW\n', hydraulicPower(hyd)/1e3, P_accessory_W/1e3);

%% ------------------------- BUILD THE DAYS -------------------------
fields = {'N72', 'S45'};
for k = 1:numel(fields)
    M = dlmread(fullfile(here, 'data', [fields{k} '_sim_inputs.csv']), ',', 1, 0);
    sched = struct('v', M(:,2), 'grade', M(:,3), 'down', M(:,4), 'rpm_set', M(:,5));
    day = buildRecordedDay(sched, cfg, pF, pI);
    fn = fullfile(here, 'results', [fields{k} '_main_planter.csv']);
    fid = fopen(fn, 'w');
    fprintf(fid, 't_s,mode,v_wheel_mps,D_N,MR_N,slip,TE,P_ax_W,P_hyd_W,P_accy_W,P_eng_W,rpm,torque_pct\n');
    fprintf(fid, '%d,%d,%.4f,%.1f,%.1f,%.5f,%.4f,%.1f,%.1f,%.1f,%.1f,%.1f,%.3f\n', ...
        [(0:numel(day.t)-1)', day.mode, day.v, day.D, day.MR, day.s, day.TE, day.P_ax, day.P_hyd, day.P_accy, day.P_eng, day.rpm, day.torque_pct]');
    fclose(fid);
    fprintf('%s: %d s written\n', fields{k}, numel(day.t));
end
