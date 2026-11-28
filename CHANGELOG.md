# Changelog

## 2026-11 — physics update and validation (ASABE AIM 2026 paper)

### Physics corrections in `buildFieldStep.m`
- **Power path.** Axle power is now gross traction × wheel speed, `P_axle = (D + MR) v/(1 − s)` (ASAE D497.7,
  GT = NT + MR). The first version used `P_db/TE` from a tractive efficiency curve and then added the motion
  resistance power again. It also added `(1 − TE) P_db` as PTO power, which is a traction loss, not a PTO load.
  Together, these overestimated the field engine power (for example, 122 → 86 kW and 315 → 173 kW in the
  example day of `main.m`).
- **PTO power** is now an input (`P_PTO_W`, default 0).
- **Draft speed.** The draft equation uses the ground speed, as in ASAE D497.7, instead of the wheel speed.
- **Slip** can be solved from the ASAE D497.7 traction equations (`solveSlip = true`) instead of being a parameter.
- **`tractive_efficiency_Bn.m` was removed.** The tractive efficiency is now an output, `P_db / P_axle`.
- **Soft spots.** These are unchanged, but they only act when the slip is an input.

### New loads and outputs
- Implement hydraulic power from the valve flow settings (`hydraulicPower.m`).
- Tractor accessory power (`P_accessory_W`) in every mode, including idle (`buildIdleStep.m`).
- Engine speed set by the operator and engine torque in % with the engine friction torque (`engineTorque.m`).
- New optional inputs: `liftMask` (recorded implement up/down), `grade_profile_pct` (map grade), and
  `v_profile` (speed vector, also in `buildTransportStep.m`).

### Fixes
- `main.m`: `speedVarName` was set to `load(...)` and `matFile` was missing, so the script stopped at the first
  transport step. The profiles are loaded by file name from `profiles/`.
  No velocity profiles or field data are included; see `profiles/README.md`.
- `main.m`: `printStepMaxima` is skipped in Octave (it needs `table`).

### New scripts
- `main_tillage_sensitivity.m` (paper Table 3), `main_planter_validation.m` (paper validation),
  and `buildRecordedDay.m`.
