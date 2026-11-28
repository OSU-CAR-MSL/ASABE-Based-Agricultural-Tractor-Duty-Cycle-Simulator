%% TRACTOR DUTY CYCLE — MAIN (example working day: chisel plowing in three fields)
% Builds a full-day tractor duty cycle:
%   - multiple idle, transport, and field-work segments
%   - all physics + noise parameters defined HERE
%   - helper functions only implement the math and stitching
%
% Modes:
%   mode = 1 -> Idle
%   mode = 2 -> Transport (road)
%   mode = 3 -> Field work

clc; close all; clear;
profDir = fullfile(fileparts(mfilename('fullpath')), 'profiles');   % velocity profiles

%% ------------------------- GLOBAL CONFIG -------------------------
g            = 9.81;        % [m/s^2] gravity
mass_kg      = 12700;       % [kg] tractor base mass
k_rot        = 1.10;        % [–] rotating inertia factor → m_eq = k_rot * mass
P_idle_kW    = 15;          % [kW] engine power at idle
B_n_base     = 55;          % [–] baseline mobility number (idle/generic)

cfg.g         = g;         
cfg.mass_kg   = mass_kg;    
cfg.k_rot     = k_rot;      
cfg.P_idle_kW = P_idle_kW;  
cfg.B_n_base  = B_n_base;

%% ------------------------- NOISE / RANDOMNESS --------------------
% Default noise settings for field operations
defaultFieldNoise.w_slow   = 61;     % [samples] slow variations (~1 min)
defaultFieldNoise.w_med    = 31;     % [samples] medium variations (~30 s)
defaultFieldNoise.p_soft   = 0.002;  % [–] probability of a "soft spot" starting
defaultFieldNoise.soft_len = 12;     % [s] duration of soft bump
defaultFieldNoise.rngSeed  = 42;     % RNG seed

% Default transport grade noise settings
defaultTransNoise.gradeFiltLen = 61; % [samples]
defaultTransNoise.gradeScale   = 0.7; % factor multiplying limit to get amplitude

%% ------------------------- INIT DAY ------------------------------
day = initDay();    % struct with empty vectors for all signals

%% ---------------------- STEP 1 — IDLE -------------------
paramsIdle1.dt_s   = 1.0;
paramsIdle1.min    = 20;
paramsIdle1.modeId = 1;

step1 = buildIdleStep(day, cfg, paramsIdle1);
day   = appendStep(day, step1);

%% -------------------- STEP 2 — TRANSPORT----------------
% Original block: vehicle_speed, grade_limit=3%
paramsT2.dt_s          = 1.0;
paramsT2.modeId        = 2;
paramsT2.matFile       = fullfile(profDir, 'Transportation_vehicle_speed.mat'); paramsT2.speedVarName = 'v';   % velocity profile [m/s] in profiles/
paramsT2.speedScale    = 1.0;

paramsT2.rho           = 1.2;        % [kg/m^3]
paramsT2.CdA           = 1.8;        % [–] comment said Cd*A, but code multiplies Af too
paramsT2.Af            = 11.2;       % [m^2] frontal area (used as in original)
paramsT2.Crr_road      = 0.012;      % rolling resistance
paramsT2.etaD          = 0.85;       % Driveline efficiency
paramsT2.etaPTO        = 0.90;       % PTO efficiency
paramsT2.Paux_move_W   = 0;          % Auxiliary Loads [w]
paramsT2.impl_mass_kg  = 0;          % implement mass in [kg]

paramsT2.gradeLimitPct = 3;                               % [%]
paramsT2.gradeBasePct  = 0;                               % [%]
paramsT2.gradeScale    = defaultTransNoise.gradeScale;    % 0.7
paramsT2.gradeFiltLen  = defaultTransNoise.gradeFiltLen;  % 61

step2 = buildTransportStep(day, cfg, paramsT2);
day   = appendStep(day, step2);

%% ----------------- STEP 2a — IDLE BUFFER -----------------
paramsIdle2a.dt_s   = 1.0; % time step
paramsIdle2a.min    = 5;  % idling time [min]
paramsIdle2a.modeId = 1;

step2a = buildIdleStep(day, cfg, paramsIdle2a);
day    = appendStep(day, step2a);

%% ----------------------- STEP 3 — FIELD WORK ---------------------
% Original: base tillage 15 cm, F_base=0.85, slip_base=0.15
paramsF3.dt_s         = 1.0;        % timestep
paramsF3.modeId       = 3;
paramsF3.fieldMin     = 120;                  % [min]
paramsF3.matFile       = fullfile(profDir, 'Field_work_vehicle_speed.mat'); paramsF3.speedVarName = 'v';   % velocity profile [m/s] in profiles/
paramsF3.speedScale   = 1.0;        % scaling velocity profile if required

paramsF3.A_draft   = 123;           % A,B,C implement parameters ASABE
paramsF3.B_draft   = 7.3;
paramsF3.C_draft   = 0;

paramsF3.width_m     = 5.49;        % implement width, in the ASABE width unit of the implement (m, tools, or rows)
paramsF3.F_base      = 0.85;        % Soil grain index [F_i] ASABE
paramsF3.F_var_pct   = 0.20;        % variation in F_i
paramsF3.T_base_cm   = 15;          % depth of implement [cm]
paramsF3.T_var_pct   = 0.15;        % variation in depth
paramsF3.soil_class  = 'tilled';

paramsF3.slip_base     = 0.15;      % slip
paramsF3.slip_var_abs  = 0.05;      % slip variation
paramsF3.B_n_base      = 40;        % B_n index
paramsF3.B_n_var_pct   = 0.45;      % variation in B_n index

paramsF3.etaD          = 0.9;       % Drive line efficiency
paramsF3.etaPTO        = 1.0;       % PTO efficiency
paramsF3.Paux_field_W  = 0;         % tractor accessory power in field [W]
paramsF3.P_PTO_W       = 0;         % PTO power of the implement [W] (0 for a chisel plow)

paramsF3.turn_len_s      = 30;      % time of turn in [s]
paramsF3.v_turn          = 0.7;     % speed during turns in [mps]

paramsF3.grade_base_pct  = 7;       % gradient in the field
paramsF3.grade_limit_pct = 7;       % variation in gradient

% Noise 
paramsF3.w_slow   = defaultFieldNoise.w_slow;
paramsF3.w_med    = defaultFieldNoise.w_med;
paramsF3.p_soft   = defaultFieldNoise.p_soft;
paramsF3.soft_len = defaultFieldNoise.soft_len;
paramsF3.rngSeed  = defaultFieldNoise.rngSeed;

step3 = buildFieldStep(day, cfg, paramsF3);
day   = appendStep(day, step3);

%% ----------------- STEP 4 — IDLE  ------------------------
paramsIdle4.dt_s   = 1.0;
paramsIdle4.min    = 60;   % N_4 = 60*60 in original
paramsIdle4.modeId = 1;

step4 = buildIdleStep(day, cfg, paramsIdle4);
day   = appendStep(day, step4);

%% -------------------- STEP 5 — TRANSPORT ----------------
% Original: variable 'velocity_profile', no grade
paramsT5.dt_s          = 1.0;
paramsT5.modeId        = 2;
paramsT5.matFile       = fullfile(profDir, 'Transport_vehicle_speed_2.mat'); paramsT5.speedVarName = 'v';   % velocity profile [m/s] in profiles/
paramsT5.speedScale    = 1.0;

paramsT5.rho           = 1.2;
paramsT5.CdA           = 1.8;
paramsT5.Af            = 11.2;
paramsT5.Crr_road      = 0.012;
paramsT5.etaD          = 0.85;
paramsT5.etaPTO        = 0.90;
paramsT5.Paux_move_W   = 0;
paramsT5.impl_mass_kg  = 0;

paramsT5.gradeLimitPct = 0;                               % flat
paramsT5.gradeBasePct  = 0;
paramsT5.gradeScale    = defaultTransNoise.gradeScale;    % still 0.7
paramsT5.gradeFiltLen  = defaultTransNoise.gradeFiltLen;  % 61

step5 = buildTransportStep(day, cfg, paramsT5);
day   = appendStep(day, step5);

%% --------------- STEP 5a — IDLE BUFFER  -------------------
paramsIdle5a.dt_s   = 1.0;
paramsIdle5a.min    = 5;
paramsIdle5a.modeId = 1;

step5a = buildIdleStep(day, cfg, paramsIdle5a);
day    = appendStep(day, step5a);

%% ----------------------- STEP 6 — FIELD WORK ---------------------
% Original: deeper tillage, F_base=1, slip_base=0.2
paramsF6.dt_s         = 1.0;
paramsF6.modeId       = 3;
paramsF6.fieldMin     = 120;
paramsF6.matFile       = fullfile(profDir, 'Field_work_vehicle_speed.mat'); paramsF6.speedVarName = 'v';   % velocity profile [m/s] in profiles/
paramsF6.speedScale   = 1.5;

paramsF6.A_draft   = 123;
paramsF6.B_draft   = 7.3;
paramsF6.C_draft   = 0;

paramsF6.width_m     = 5.49;
paramsF6.F_base      = 1.0;
paramsF6.F_var_pct   = 0.20;
paramsF6.T_base_cm   = 25;
paramsF6.T_var_pct   = 0.30;
paramsF6.soil_class  = 'tilled';

paramsF6.slip_base     = 0.20;
paramsF6.slip_var_abs  = 0.05;
paramsF6.B_n_base      = 40;
paramsF6.B_n_var_pct   = 0.30;

paramsF6.etaD          = 0.9;
paramsF6.etaPTO        = 1.0;
paramsF6.Paux_field_W  = 0;
paramsF6.P_PTO_W       = 0;

paramsF6.turn_len_s      = 30;
paramsF6.v_turn          = 0.7;

paramsF6.grade_base_pct  = 0;
paramsF6.grade_limit_pct = 10;

% Noise: same LP windows, but no soft-slip bumps (p_soft = 0)
paramsF6.w_slow   = defaultFieldNoise.w_slow;
paramsF6.w_med    = defaultFieldNoise.w_med;
paramsF6.p_soft   = 0.0;                      % disable soft events
paramsF6.soft_len = defaultFieldNoise.soft_len;
paramsF6.rngSeed  = defaultFieldNoise.rngSeed;

step6 = buildFieldStep(day, cfg, paramsF6);
day   = appendStep(day, step6);

%% ----------------- STEP 7 — IDLE ------------------------
paramsIdle7.dt_s   = 1.0;
paramsIdle7.min    = 20;
paramsIdle7.modeId = 1;

step7 = buildIdleStep(day, cfg, paramsIdle7);
day   = appendStep(day, step7);

%% -------------------- STEP 8 — TRANSPORT  ---------------
% Original:  grade limit = 0 (flat)
paramsT8.dt_s          = 1.0;
paramsT8.modeId        = 2;
paramsT8.matFile       = fullfile(profDir, 'Transportation_vehicle_speed.mat'); paramsT8.speedVarName = 'v';   % velocity profile [m/s] in profiles/
paramsT8.speedScale    = 2.0;

paramsT8.rho           = 1.2;
paramsT8.CdA           = 1.8;
paramsT8.Af            = 11.2;
paramsT8.Crr_road      = 0.012;
paramsT8.etaD          = 0.85;
paramsT8.etaPTO        = 0.90;
paramsT8.Paux_move_W   = 0;
paramsT8.impl_mass_kg  = 0;

paramsT8.gradeLimitPct = 0;
paramsT8.gradeBasePct  = 0;
paramsT8.gradeScale    = defaultTransNoise.gradeScale;
paramsT8.gradeFiltLen  = defaultTransNoise.gradeFiltLen;

step8 = buildTransportStep(day, cfg, paramsT8);
day   = appendStep(day, step8);

%% --------------- STEP 8a — IDLE BUFFER -------------------
paramsIdle8a.dt_s   = 1.0;
paramsIdle8a.min    = 5;
paramsIdle8a.modeId = 1;

step8a = buildIdleStep(day, cfg, paramsIdle8a);
day    = appendStep(day, step8a);

%% ----------------------- STEP 9 — FIELD WORK ---------------------
% Original: shallow tillage, F_base=0.65
paramsF9.dt_s         = 1.0;
paramsF9.modeId       = 3;
paramsF9.fieldMin     = 150;
paramsF9.matFile       = fullfile(profDir, 'Field_work_vehicle_speed.mat'); paramsF9.speedVarName = 'v';   % velocity profile [m/s] in profiles/
paramsF9.speedScale   = 0.8;

paramsF9.A_draft   = 123;
paramsF9.B_draft   = 7.3;
paramsF9.C_draft   = 0;

paramsF9.width_m     = 5.49;
paramsF9.F_base      = 0.65;
paramsF9.F_var_pct   = 0.20;
paramsF9.T_base_cm   = 5;
paramsF9.T_var_pct   = 0.50;
paramsF9.soil_class  = 'tilled';

paramsF9.slip_base     = 0.10;
paramsF9.slip_var_abs  = 0.05;
paramsF9.B_n_base      = 40;
paramsF9.B_n_var_pct   = 0.15;

paramsF9.etaD          = 0.9;
paramsF9.etaPTO        = 1.0;
paramsF9.Paux_field_W  = 0;
paramsF9.P_PTO_W       = 0;

paramsF9.turn_len_s      = 30;
paramsF9.v_turn          = 0.7;

paramsF9.grade_base_pct  = 3;
paramsF9.grade_limit_pct = 7;

paramsF9.w_slow   = defaultFieldNoise.w_slow;
paramsF9.w_med    = defaultFieldNoise.w_med;
paramsF9.p_soft   = defaultFieldNoise.p_soft;   % enable soft events again
paramsF9.soft_len = defaultFieldNoise.soft_len;
paramsF9.rngSeed  = defaultFieldNoise.rngSeed;

step9 = buildFieldStep(day, cfg, paramsF9);
day   = appendStep(day, step9);

%% ----------------- STEP 10 — IDLE -----------------------
% Original code: N_10 = 20*60 (comment said 1 hour but math = 20 min)
paramsIdle10.dt_s   = 1.0;
paramsIdle10.min    = 20;
paramsIdle10.modeId = 1;

step10 = buildIdleStep(day, cfg, paramsIdle10);
day    = appendStep(day, step10);

%% ----------------- SAVE FULL DAY ---------------------------------
save('Full_day1.mat', 'day');

%% ----------------- PLOTTING --------------------------------------
col_idle  = [0.8500, 0.3250, 0.0980];
col_move  = [0.9290, 0.6940, 0.1250];
col_field = [0.0000, 0.4470, 0.7410];
colors    = [col_idle; col_move; col_field];

th = day.t / 3600;               % [h] time
P_mr_full      = day.MR .* day.v;
P_drawbar_full = day.D  .* day.v;

% Figure 11: MR, Drawbar, PTO
figure(11); clf;
subplot(3,1,1);
plotDayByMode(th, P_mr_full/1000, day.mode, colors, ...
    'MR Power [kW]', 'Motion Resistance Power', true);

subplot(3,1,2);
plotDayByMode(th, P_drawbar_full/1000, day.mode, colors, ...
    'Drawbar Power [kW]', 'Drawbar Power', false);

subplot(3,1,3);
plotDayByMode(th, day.P_PTO/1000, day.mode, colors, ...
    'PTO Power [kW]', 'PTO Power', false);
xlabel('Time [h]');

% Figure 12: Velocity, tractive power, engine power
figure(12); clf;
subplot(3,1,1);
plotDayByMode(th, day.v*3.6, day.mode, colors, ...
    'Velocity [km/h]', 'Velocity', true);

subplot(3,1,2);
plotDayByMode(th, day.P_w/1000, day.mode, colors, ...
    'Traction Power [kW]', 'Total Tractive Power (Drawbar + MR)', false);

subplot(3,1,3);
plotDayByMode(th, day.P_eng/1000, day.mode, colors, ...
    'Engine Power [kW]', 'Engine Power', false);
xlabel('Time [h]');

% Simple overview plots
figure(3); clf;
plot(th, day.v*3.6, 'LineWidth',1.2);
grid on; xlabel('Time [h]'); ylabel('km/h'); title('Whole-Day Velocity');

figure(4); clf;
plot(th, day.P_eng/1000, 'LineWidth',1.2);
grid on; xlabel('Time [h]'); ylabel('kW'); title('Whole-Day Engine Power');

figure(5); clf;
plot(th, day.P_w/1000, 'LineWidth',1.2);
grid on; xlabel('Time [h]'); ylabel('kW'); title('Whole-Day Tractive Power');

%% ----------------- MAXIMUMS / SUMMARY TABLE ----------------------
try
    printStepMaxima(day);          % uses table(): MATLAB only
catch
    disp('printStepMaxima needs MATLAB (table)');
end
