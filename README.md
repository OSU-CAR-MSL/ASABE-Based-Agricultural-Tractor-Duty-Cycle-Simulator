# Tractor Duty Cycle Simulator (MATLAB)

A modular MATLAB implementation of a full-day agricultural tractor duty cycle based on ASAE D497.7
(Agricultural Machinery Management Data). It stitches together **idle**, **transport**, and **field work**
segments at 1 Hz and computes, for every second:

- implement draft force and drawbar power (ASAE D497.7 draft equation)
- motion resistance, gross traction, and slip (ASAE D497.7 / Brixius traction equations)
- axle power, implement hydraulic power, tractor accessory power, and PTO power
- engine power, and engine torque in % of the reference torque (SAE J1939 convention) with the engine friction torque
- colored plots by operating mode and a summary of the maxima per mode

All physical and noise parameters are set in the main scripts. The helper functions only implement the
math and the stitching. The code runs in MATLAB and in GNU Octave (`printStepMaxima` needs MATLAB).

This code accompanies: H. Abououf, A. Hanif, Q. Ahmed, S. A. Shearer, *Duty Cycle Generation Framework for
Fuel Efficiency and Electrified Tractor Design*, ASABE Annual International Meeting, Paper No. 2601558, 2026.

## Main scripts

| Script | What it does |
|---|---|
| `main.m` | Example working day: chisel plowing in three fields with different soils, depths, grades, and speeds, with field variability (noise) on. |
| `main_tillage_sensitivity.m` | Paper Table 3: baseline chisel plowing operation and six one-at-a-time cases (velocity, grade, depth, slip, mobility number, soil texture). Noise off. Writes `results/sensitivity_results.csv`. |
| `main_planter_validation.m` | Paper validation: rebuilds recorded planting days from a recorded schedule (speed, implement up/down, grade, engine speed setting). The recorded data are not included; see the header of the script for the input format. |

## Functions

| Function | Role |
|---|---|
| `buildIdleStep.m` | Idle: engine power = tractor accessories + implement hydraulics (or a constant idle power). |
| `buildTransportStep.m` | Road transport: rolling resistance, grade, aerodynamic drag, inertia. |
| `buildFieldStep.m` | Field work: draft, motion resistance, slip, axle power, hydraulics, accessories, engine power and torque. |
| `hydraulicPower.m` | P_hyd = sum(Q_i dp_i) / eta_pump from the valve flow settings. |
| `engineTorque.m` | torque % = 100 P_eng / (omega T_ref) + friction %(rpm). |
| `buildRecordedDay.m` | Cuts a recorded schedule into idle and field steps and joins them. |
| `initDay.m`, `appendStep.m`, `fixStepLength.m` | Day record and stitching. |
| `plotDayByMode.m`, `printStepMaxima.m` | Plots by mode, maxima table. |

## Field work model
```
D       = F_i (A + B S + C S^2) w T                    ASAE D497.7 draft (S = ground speed, km/h; T = 1 for planters)
MR      = W (1/Bn + 0.04 + 0.5 s / sqrt(Bn)) + W sin(theta)
GT      = W [0.88 (1 - e^(-0.1 Bn)) (1 - e^(-7.5 s)) + 0.04]
s       : input, or solved from GT(s) - MR(s) = D       (p.solveSlip = true)
P_axle  = (D + MR) v / (1 - s)
P_eng   = (P_axle + max(F_in v_t, 0)) / eta_D + P_PTO / eta_PTO + P_hyd + P_accessory
```
Optional inputs of `buildFieldStep`: `v_profile` (speed profile vector), `liftMask` (implement up/down from a
recording), `grade_profile_pct` (grade from map data), `solveSlip`, `P_PTO_W`, `hyd`, `P_accessory_W`, `rpm_set`, `eng`.

## Velocity profiles
No velocity profiles or field data are included in this repository. Place your own profiles in `profiles/`
as .mat files with one variable `v` (ground speed, m/s, 1 s steps). The file names the examples expect are
listed in `profiles/README.md`. A speed vector can also be passed directly with `p.v_profile`.

## Noise
Field variability (soil texture parameter, depth, slip, mobility number, grade, soft-soil spots) is generated
from a seeded random signal (`rngSeed`). The results are reproducible with the noise on or off. Set the
variations (`F_var_pct`, `T_var_pct`, `slip_var_abs`, `B_n_var_pct`, `p_soft`) to 0 for a deterministic duty cycle.

## Parameters taken from recorded data
In the planter validation, the tractor accessory power (14.5 kW), the hydraulic circuit pressure (66 bar), and
the driveline efficiency (0.71) were taken from the recorded data. For other tractors and operations, they can
be assumed from the tractor and implement specifications or from typical values of the specific operation.

See `CHANGELOG.md` for the changes from the first version.
