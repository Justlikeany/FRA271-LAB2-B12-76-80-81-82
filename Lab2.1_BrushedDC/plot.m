%% analyze_MotorXploer.m
% Loads and analyzes step-sweep data from Set1_F5Hz_R1.mat (MotorXploer)

clear; clc; close all;

%% 1. Load Data & Print Metadata
matFile = 'C:\Users\asus\Downloads\MotorXploer-Lab21-AutoRun-main\MotorXploer-Lab21-AutoRun-main\Lab21_Data\Set1_F5Hz_R1.mat';
data = load(matFile);
meta  = data.meta;
steps = data.steps;   % 1x11 struct array (0% to 100% duty)
nSteps = numel(steps);

fprintf('Model: %s | Set: %d | Round: %d | Freq: %.1f Hz (Applied: %.1f Hz)\n', ...
    meta.model, meta.set, meta.round, meta.freq_Hz, meta.freq_applied_Hz);
fprintf('Ts: %.4f s | Step Duration: %.1f s | Steps: %d | Echo Mismatches: %d\n\n', ...
    meta.Ts, meta.step_duration_s, nSteps, meta.echo_mismatch_steps);

%% 2. Steady-State Analysis & Optional Sensor Calibration
tSettle = 2.0;          % Ignore initial transient [s] in each 10 s step
loadcellScale = 1.0;    % Replace with physical calibration factor (e.g., N/count or g/count)
currentScale  = 1.0;    % Replace with physical calibration factor (e.g., A/count)

% Preallocate summary vectors
duty_pct      = zeros(nSteps, 1);
pwm_cmd       = zeros(nSteps, 1);
pwm_echo_mean = zeros(nSteps, 1);
omega_mean    = zeros(nSteps, 1);
omega_std     = zeros(nSteps, 1);
loadcell_mean = zeros(nSteps, 1);
loadcell_std  = zeros(nSteps, 1);
current_mean  = zeros(nSteps, 1);
current_std   = zeros(nSteps, 1);
echo_ok       = false(nSteps, 1);

for k = 1:nSteps
    idx = steps(k).t >= tSettle;
    
    duty_pct(k)      = steps(k).duty_pct;
    pwm_cmd(k)       = steps(k).pwm_cmd;
    echo_ok(k)       = logical(steps(k).echo_ok);
    
    pwm_echo_mean(k) = mean(steps(k).pwm_echo(idx));
    omega_mean(k)    = mean(steps(k).omega(idx));
    omega_std(k)     = std(steps(k).omega(idx));
    loadcell_mean(k) = mean(steps(k).loadcell(idx));
    loadcell_std(k)  = std(steps(k).loadcell(idx));
    current_mean(k)  = mean(steps(k).current(idx));
    current_std(k)   = std(steps(k).current(idx));
end

% Zero-offset signals relative to 0% duty step (step 1)
loadcell_cal = (loadcell_mean - loadcell_mean(1)) * loadcellScale;
current_cal  = (current_mean  - current_mean(1))  * currentScale;

summaryTbl = table(duty_pct, pwm_cmd, pwm_echo_mean, echo_ok, ...
    omega_mean, omega_std, loadcell_mean, loadcell_cal, loadcell_std, ...
    current_mean, current_cal, current_std);
disp(summaryTbl);

%% 3. Plot Steady-State Sweep Curves
figure('Name', 'Steady-State Step Sweep', 'Position', [100 100 1000 700]);
tl1 = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl1, sprintf('%s — Set %d, Round %d (%.1f Hz, Steady-State t >= %.1f s)', ...
    meta.model, meta.set, meta.round, meta.freq_applied_Hz, tSettle), 'FontWeight', 'bold');

nexttile;
errorbar(duty_pct, omega_mean, omega_std, '-o', 'LineWidth', 1.4);
grid on; xlabel('Duty Cycle (%)'); ylabel('\omega (rad/s)');
title('Angular Velocity vs. Duty Cycle');

nexttile;
errorbar(duty_pct, loadcell_mean, loadcell_std, '-s', 'LineWidth', 1.4);
grid on; xlabel('Duty Cycle (%)'); ylabel('Loadcell (ADC raw)');
title('Loadcell vs. Duty Cycle');

nexttile;
errorbar(duty_pct, current_mean, current_std, '-^', 'LineWidth', 1.4);
grid on; xlabel('Duty Cycle (%)'); ylabel('Current (ADC raw)');
title('Motor Current vs. Duty Cycle');

nexttile;
plot(duty_pct, pwm_cmd, '--k', 'LineWidth', 1.2, 'DisplayName', 'PWM Command'); hold on;
plot(duty_pct, pwm_echo_mean, '-d', 'LineWidth', 1.4, 'DisplayName', 'PWM Echo (Mean)');
grid on; xlabel('Duty Cycle (%)'); ylabel('PWM Counts');
title('PWM Command vs. Echo'); legend('Location', 'northwest');

%% 4. Plot Full Time-Series Across All Steps
figure('Name', 'Step Time-Series', 'Position', [150 150 1100 800]);
tl2 = tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl2, sprintf('%s — Full Step Sweep Time-Series (%.1f Hz)', ...
    meta.model, meta.freq_applied_Hz), 'FontWeight', 'bold');

ax1 = nexttile; hold on; grid on; ylabel('\omega (rad/s)');
ax2 = nexttile; hold on; grid on; ylabel('Loadcell (ADC)');
ax3 = nexttile; hold on; grid on; ylabel('Current (ADC)');
ax4 = nexttile; hold on; grid on; ylabel('PWM Echo'); xlabel('Absolute Time t_{abs} (s)');

for k = 1:nSteps
    plot(ax1, steps(k).t_abs, steps(k).omega, 'LineWidth', 1.0);
    plot(ax2, steps(k).t_abs, steps(k).loadcell, 'LineWidth', 1.0);
    plot(ax3, steps(k).t_abs, steps(k).current, 'LineWidth', 1.0);
    plot(ax4, steps(k).t_abs, steps(k).pwm_echo, 'LineWidth', 1.0);
end
linkaxes([ax1, ax2, ax3, ax4], 'x');

%% 5. Export Summary Table to CSV
outCsv = strrep(matFile, '.mat', '_summary.csv');
writetable(summaryTbl, outCsv);
fprintf('Saved steady-state summary to %s\n', outCsv);