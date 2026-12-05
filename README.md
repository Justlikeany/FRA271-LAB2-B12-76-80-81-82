# FRA271 Lab 2: Actuators (Group B12)

Members: 68340500076, 68340500080, 68340500081, 68340500082

Report: `B12.pdf`

## Folder structure

| Folder | Contents |
|---|---|
| `Simulink/` | `MotorXploer.slx` (Simulink/Waijung host model) and `motorxplorer.bin` (Nucleo firmware) |
| `Lab2.1_BrushedDC/` | `MotorXploer_Lab21_AutoRun.m` (no-load PWM frequency × duty sweep), `Lab21_Data/` (36 files = 12 PWM frequencies × 3 rounds), `MotorXploer_Lab21_StallTest_AutoRun.m` (locked-shaft stall test, arm 0.12 m), `Lab21_Stall_Data/` (12 files = 4 PWM frequencies × 3 rounds), `plot.m` |
| `Lab2.2_Stepper/` | `MotorXploer_Lab32_StepperAutoRun.m` (step-frequency sweep 0–13 kHz for each DRV8825 mode) and `Lab32_Stepper_Data/` (18 files `ModeX_..._Rz.mat` = 6 modes × 3 rounds) |
| `Lab2.3_BLDC/` | `Oscilloscope_Screenshots/` (3-phase BEMF captures at 2000/3500/5000/6500/8000 rpm, 3–4 repeats each), `BLDC_Explorer.bin` (firmware) and `BLDC_Explorer.stwb6` (MC Workbench 6-step sensorless configuration) |
| `Analysis/` | `FRA271_Lab2_plots.m` (all analysis and report figures) and `figs/` (exported figures) |

## How to reproduce the figures

1. Open MATLAB (R2018b or newer, with Signal Processing Toolbox).
2. Set the MATLAB Current Folder to `Analysis/` and run `FRA271_Lab2_plots.m` (data paths point to `../Lab2.1_BrushedDC/Lab21_Data` and `../Lab2.2_Stepper/Lab32_Stepper_Data`).
3. Figures are saved to `figs/`, and the numbers used in the report are printed to the Command Window.

Program details are explained in the appendix of the report.
