%% FRA271 Lab 2 (Group B12) - analysis and figures for the report
% (repository version) Run this file from the Analysis/ folder.
% Original note: put this file in the "DataLabMotor" folder (unzip DataLabMotor-...zip first),
% so that these sub-folders exist next to it:
%   MotorXploer-Lab21-AutoRun-main/Lab21_Data   (Lab 2.1, 36 files)
%   New folder/Lab32_Stepper_Data               (Lab 2.2, 18 files)
% Run section by section (Ctrl+Enter) or the whole file (F5).
% Figures are saved as PNG in ./figs. Numbers used in the report are printed
% to the Command Window. Needs Signal Processing Toolbox (pwelch, tfestimate, butter).

clear; close all; clc;
try, set(groot, 'defaultFigureTheme', 'light'); catch, end   % white figures even in MATLAB dark mode (R2025a+)
L21DIR = fullfile('..', 'Lab2.1_BrushedDC', 'Lab21_Data');
L22DIR = fullfile('..', 'Lab2.2_Stepper', 'Lab32_Stepper_Data');
LSTDIR = fullfile('..', 'Lab2.1_BrushedDC', 'Lab21_Stall_Data');   % locked-shaft (stall) test
OUT = 'figs'; if ~exist(OUT, 'dir'), mkdir(OUT); end

fs = 1000;            % sample rate [Hz] (Ts = 1 ms)
Vs = 12;              % motor supply [V]
kI = 12.446;          % current scale of the Simulink MATLAB Function block [mA/count]
tSettle = 2;          % ignore the first 2 s of every 10 s step

%% ======================= LAB 2.1  DC MOTOR =============================
FREQS = [1 5 10 50 100 200 500 1000 2000 5000 10000 20000];
DUTY  = 0:10:100;
nF = numel(FREQS); nR = 3; nD = numel(DUTY);
W = zeros(nF, nR, nD); I = W; DC = cell(nF, nR);

files = dir(fullfile(L21DIR, 'Set*_F*Hz_R*.mat'));
for n = 1:numel(files)
    tok = regexp(files(n).name, '_F(\d+)Hz_R(\d)', 'tokens', 'once');
    F = str2double(tok{1}); r = str2double(tok{2});
    i = find(FREQS == F);
    if isempty(i), continue; end
    d = load(fullfile(files(n).folder, files(n).name), 'steps');
    s = d.steps; DC{i, r} = s;
    adc0 = mean(s(1).current(s(1).t >= tSettle));      % offset at duty 0 %
    for k = 1:nD
        m = s(k).t >= tSettle;
        W(i, r, k) = abs(mean(s(k).omega(m)));
        I(i, r, k) = (mean(s(k).current(m)) - adc0) * kI / 1000;   % [A]
    end
end
Wm = reshape(mean(W, 2), nF, nD);  Ws = reshape(std(W, 1, 2), nF, nD);
Im = reshape(mean(I, 2), nF, nD);  Is = reshape(std(I, 1, 2), nF, nD);
labels = arrayfun(@fLabel, FREQS, 'UniformOutput', false);
cm = parula(nF + 2);

% ---- Speed and current vs duty -----------------------------------------
fig = figure('Color', 'w', 'Position', [100 100 1100 420]);
subplot(1, 2, 1); hold on; grid on;
for i = 1:nF
    errorbar(DUTY, Wm(i, :), Ws(i, :), '-o', 'Color', cm(i, :), 'MarkerSize', 3, 'LineWidth', 1.2);
end
xlabel('Duty cycle (%)'); ylabel('|\omega| (rad/s)'); title('Speed vs Duty at each PWM frequency');
subplot(1, 2, 2); hold on; grid on;
for i = 1:nF
    errorbar(DUTY, Im(i, :), Is(i, :), '-o', 'Color', cm(i, :), 'MarkerSize', 3, 'LineWidth', 1.2);
end
xlabel('Duty cycle (%)'); ylabel('Mean current (A)'); title('Current vs Duty at each PWM frequency');
legend(labels, 'NumColumns', 2, 'FontSize', 7, 'Location', 'southeast');
saveFig(fig, OUT, 'dc_w_i_duty');

fprintf('\n===== Lab 2.1: mean |omega| (rad/s), rows = PWM freq, cols = duty 0..100 %% =====\n');
for i = 1:nF, fprintf('%8s', labels{i}); fprintf('%7.1f', Wm(i, :)); fprintf('\n'); end
fprintf('\nDead zone (first duty with |omega| > 1 rad/s):\n');
for i = 1:nF, fprintf('  %8s : %d %%\n', labels{i}, DUTY(find(Wm(i, :) > 1, 1))); end

% ---- Motor constants from the linear region ----------------------------
KeL = []; IRL = []; I0L = [];
sel = DUTY >= 40;
for i = find(FREQS >= 500)
    for r = 1:nR
        p = polyfit(Vs * DUTY(sel) / 100, reshape(W(i, r, sel), 1, []), 1);
        KeL(end+1) = 1 / p(1);  IRL(end+1) = -p(2) / p(1);       %#ok<SAGROW>
        I0L(end+1) = mean(I(i, r, sel));                           %#ok<SAGROW>
    end
end
Ke = mean(KeL); Kt = Ke; IR = mean(IRL); I0 = mean(I0L); Ra = IR / I0;
w_nl = Wm(end, end);
Tst = Kt * (Vs / Ra - I0);  Ist = Vs / Ra;
fprintf('\nKe = Kt = %.4f +/- %.4f   I0*Ra = %.2f V   I0 = %.2f A   Ra = %.2f ohm\n', Ke, std(KeL, 1), IR, I0, Ra);
fprintf('No-load speed (12 V) = %.1f rad/s (%.0f rpm)   Stall current = %.2f A   Stall torque = %.3f N.m\n', ...
        w_nl, w_nl * 60 / (2*pi), Ist, Tst);


% ---- Stall test (locked shaft, arm r = 0.12 m pressing a scale) ----------
SFR = [20 200 2000 20000]; SD = [25 50 75 100];
TS = nan(4, 3, 4); IS = TS;
files = dir(fullfile(LSTDIR, 'Set*_F*Hz_R*.mat'));
for n = 1:numel(files)
    tok = regexp(files(n).name, '_F(\d+)Hz_R(\d)', 'tokens', 'once');
    i = find(SFR == str2double(tok{1})); r = str2double(tok{2});
    d = load(fullfile(files(n).folder, files(n).name), 'steps'); s = d.steps;
    for k = 1:numel(s)
        j = find(SD == s(k).duty_pct);
        TS(i, r, j) = s(k).torque_Nm;                                  % = scale(g)*9.81/1000*0.12
        IS(i, r, j) = mean(s(k).current_A(s(k).t >= tSettle)) / 1000;  % [A]
    end
end
RT = TS ./ IS; RT(TS <= 0) = NaN; RT = RT(:, :, 2:end);
KtM = mean(RT(:), 'omitnan'); KtSD = std(RT(:), 1, 'omitnan');
fprintf('\nStall test: Kt = tau/I = %.4f +/- %.4f N.m/A (Ke from no-load = %.4f)\n', KtM, KtSD, Ke);
T100 = TS(:, :, 4); fprintf('Stall torque at 100%% duty (12 V) = %.4f +/- %.4f N.m (all), current %.2f A\n', mean(T100(:)), std(T100(:), 1), mean(reshape(IS(:, :, 4), [], 1)));
for i = 1:4, fprintf('  %6s : tau = %s N.cm\n', fLabel(SFR(i)), sprintf('%6.2f', reshape(mean(TS(i, :, :), 2), 1, [])*100)); end
fig = figure('Color', 'w', 'Position', [100 100 1100 420]);
subplot(1, 2, 1); hold on; grid on;
for i = 1:4, errorbar(SD, reshape(mean(TS(i, :, :), 2), 1, [])*100, reshape(std(TS(i, :, :), 1, 2), 1, [])*100, '-o', 'DisplayName', fLabel(SFR(i))); end
xlabel('Duty cycle (%)'); ylabel('Stall torque (N\cdotcm)'); title('Stall torque vs Duty (locked shaft)'); legend('Location', 'northwest');
subplot(1, 2, 2); hold on; grid on;
for i = 1:4, plot(reshape(IS(i, :, :), 1, []), reshape(TS(i, :, :), 1, [])*100, 'o', 'DisplayName', fLabel(SFR(i))); end
plot([0 4.5], KtM*[0 4.5]*100, 'k--', 'DisplayName', sprintf('\\tau = %.4f I', KtM));
xlabel('Motor current (A)'); ylabel('Stall torque (N\cdotcm)'); title('Torque vs Current \rightarrow K_t'); legend('Location', 'northwest');
saveFig(fig, OUT, 'dc_stall');

% ---- Characteristic curves at 12 V --------------------------------------
T  = linspace(0, Tst, 400);
Ia = I0 + T / Kt;  w = (Vs - Ia * Ra) / Ke;  P = T .* w;  eta = P ./ (Vs * Ia);
[etaMax, kE] = max(eta);  [Pmax, kP] = max(P);
fprintf('Max efficiency %.1f %% at T = %.1f N.cm, w = %.1f rad/s, I = %.2f A\n', etaMax*100, T(kE)*100, w(kE), Ia(kE));
fprintf('Max power %.2f W at T = %.1f N.cm\n', Pmax, T(kP)*100);

fig = figure('Color', 'w', 'Position', [100 100 1000 380]);
subplot(1, 2, 1); hold on; grid on;
plot(T*100, w, 'LineWidth', 1.5); plot(T*100, Ia*100, 'LineWidth', 1.5);
xlabel('Torque (N\cdotcm)'); legend('Speed \omega (rad/s)', 'Current I (A) \times100', 'Location', 'north');
title('Speed / Current vs Torque (12 V)');
subplot(1, 2, 2); grid on;
yyaxis left;  plot(T*100, P, 'LineWidth', 1.5); ylabel('Output power (W)');
yyaxis right; plot(T*100, eta*100, 'LineWidth', 1.5); ylabel('Efficiency (%)');
xline(T(kE)*100, ':'); xlabel('Torque (N\cdotcm)'); title('Power / Efficiency vs Torque (12 V)');
saveFig(fig, OUT, 'dc_char');

fig = figure('Color', 'w', 'Position', [100 100 560 380]); hold on; grid on;
for dd = [40 60 80 100]
    V = Vs * dd / 100;  TT = linspace(0, Kt * (V / Ra - I0), 50);
    plot(TT*100, (V - (I0 + TT / Kt) * Ra) / Ke, 'LineWidth', 1.5, 'DisplayName', sprintf('Duty %d%% (%.1f V)', dd, V));
end
xlabel('Torque (N\cdotcm)'); ylabel('\omega (rad/s)'); legend; title('Speed-Torque at different PWM duty');
saveFig(fig, OUT, 'dc_speed_torque_duty');

% ---- Electromechanical efficiency eta_em = Ke*w/(D*Vs) -------------------
ETA = Ke * Wm ./ (Vs * DUTY / 100);  ETA(:, 1) = NaN;
fig = figure('Color', 'w', 'Position', [100 100 600 400]); hold on; grid on;
for i = 1:nF, plot(DUTY(2:end), ETA(i, 2:end)*100, '-o', 'Color', cm(i, :), 'MarkerSize', 3); end
xlabel('Duty cycle (%)'); ylabel('\eta_{em} = K_e\omega/(D V_s) (%)'); title('Electromechanical efficiency vs Duty');
legend(labels, 'NumColumns', 2, 'FontSize', 7, 'Location', 'southeast');
saveFig(fig, OUT, 'dc_eta');

% ---- FFT (Welch PSD) of raw speed at duty 50 % ---------------------------
fig = figure('Color', 'w', 'Position', [100 100 1100 520]);
Fsel = [5 10 50 100 200 20000];
for j = 1:numel(Fsel)
    s = DC{FREQS == Fsel(j), 1};  x = s(6).omega - mean(s(6).omega);      % step 6 = duty 50 %
    [Pxx, f] = pwelch(x, hann(4096), [], 4096, fs);
    subplot(2, 3, j); semilogy(f, Pxx); grid on; xlim([0 500]); hold on;
    if Fsel(j) < 500, xline(Fsel(j), 'r:'); end
    xline(abs(mean(s(6).omega)) / (2*pi), 'g--');
    [~, kk] = max(Pxx(2:end)); title(sprintf('PWM %s (peak %.1f Hz)', fLabel(Fsel(j)), f(kk+1)));
    xlabel('Frequency (Hz)'); ylabel('PSD of \omega');
end
sgtitle('Welch PSD of speed at 50% duty (red: PWM freq, green: shaft rotation freq)');
saveFig(fig, OUT, 'dc_fft');

% ---- Bode plot of the speed low-pass filter ------------------------------
x = []; y = [];
for F = [1 5 10 50 100 200 500]
    for r = 1:nR
        s = DC{FREQS == F, r};
        for k = 2:nD
            x = [x; s(k).omega(:) - mean(s(k).omega)];            %#ok<AGROW>
            y = [y; s(k).omega_filt(:) - mean(s(k).omega_filt)];  %#ok<AGROW>
        end
    end
end
[H, f] = tfestimate(x, y, hann(2048), [], 2048, fs);
C = mscohere(x, y, hann(2048), [], 2048, fs);
[b, a] = butter(2, 10 / (fs/2));  Hb = freqz(b, a, f, fs);
m = f > 0.4 & C > 0.5;
fig = figure('Color', 'w', 'Position', [100 100 640 520]);
subplot(2, 1, 1); semilogx(f(m), 20*log10(abs(H(m))), '.', f(2:end), 20*log10(abs(Hb(2:end))), 'r', 'LineWidth', 1.5);
grid on; yline(-3, ':'); ylim([-60 5]); xlim([0.5 300]); ylabel('Magnitude (dB)');
legend('Measured (\omega \rightarrow \omega_{filt})', '2nd-order Butterworth, f_c = 10 Hz', 'Location', 'southwest');
title('Bode plot of the speed low-pass filter');
subplot(2, 1, 2); semilogx(f(m), unwrap(angle(H(m)))*180/pi, '.', f(2:end), unwrap(angle(Hb(2:end)))*180/pi, 'r', 'LineWidth', 1.5);
grid on; xlim([0.5 300]); ylabel('Phase (deg)'); xlabel('Frequency (Hz)');
saveFig(fig, OUT, 'dc_bode');
for fq = [10 20 50], [~, kk] = min(abs(f - fq)); fprintf('Filter |H| at %d Hz = %.1f dB\n', fq, 20*log10(abs(H(kk)))); end

% ---- Before / after filter (PWM 50 Hz, duty 50 %) -------------------------
s = DC{FREQS == 50, 1}; k = 6; t = s(k).t; sel = t >= 4 & t <= 5;
fig = figure('Color', 'w', 'Position', [100 100 1100 380]);
subplot(1, 2, 1); plot(t(sel), abs(s(k).omega(sel)), t(sel), abs(s(k).omega_filt(sel)), 'LineWidth', 1.2); grid on;
xlabel('Time (s)'); ylabel('rad/s'); legend('Raw \omega', 'Filtered \omega'); title('PWM 50 Hz, duty 50%: time domain');
subplot(1, 2, 2);
[P1, f1] = pwelch(s(k).omega - mean(s(k).omega), hann(4096), [], 4096, fs);
[P2, f2] = pwelch(s(k).omega_filt - mean(s(k).omega_filt), hann(4096), [], 4096, fs);
semilogy(f1, P1, f2, P2); grid on; xlim([0 200]); xlabel('Frequency (Hz)'); ylabel('PSD');
legend('Raw', 'Filtered'); title('Frequency domain (spectrum)');
saveFig(fig, OUT, 'dc_filter_time');
fprintf('Speed SD raw = %.1f rad/s, filtered = %.1f rad/s\n', std(s(k).omega, 1), std(s(k).omega_filt, 1));

%% ======================= LAB 2.2  STEPPER ===============================
MODES = [1 2 4 8 16 32];
mname = {'Full step', 'Half step', '1/4', '1/8', '1/16', '1/32'};
files = dir(fullfile(L22DIR, 'Mode*_R*.mat'));
SW = []; ST = {};
for n = 1:numel(files)
    d = load(fullfile(files(n).folder, files(n).name), 'steps', 'meta');
    md = d.meta.microstep_div; r = d.meta.round; j = find(MODES == md);
    st = d.steps; fq = [st.freq_applied_Hz];
    for k = 1:numel(st)
        SW(j, r, k) = abs(mean(st(k).omega_filt(st(k).t >= tSettle)));   %#ok<SAGROW>
    end
    ST{j, r} = st;
end
SWm = reshape(mean(SW, 2), numel(MODES), []); SWs = reshape(std(SW, 1, 2), numel(MODES), []);

fig = figure('Color', 'w', 'Position', [100 100 700 450]); hold on; grid on;
co = lines(numel(MODES));
for j = 1:numel(MODES)
    errorbar(fq/1000, SWm(j, :), SWs(j, :), '-o', 'Color', co(j, :), 'MarkerSize', 3, 'DisplayName', [mname{j} ' (measured)']);
    plot(fq/1000, 2*pi*fq/(200*MODES(j)), ':', 'Color', co(j, :), 'HandleVisibility', 'off');
end
ylim([0 160]); xlabel('Step frequency (kHz)'); ylabel('|\omega| (rad/s)'); legend('Location', 'northwest');
title('Stepper speed vs step frequency (dotted = theory 2\pif/(200k))');
saveFig(fig, OUT, 'st_w_f');

fprintf('\n===== Lab 2.2: loss step (|w - theory| > 5 %%) =====\n');
for j = 1:numel(MODES)
    for r = 1:nR
        th = 2*pi*fq/(200*MODES(j));  bad = find(abs(reshape(SW(j, r, :), 1, []) - th) > 0.05*th & fq > 0, 1);
        if isempty(bad), fprintf('  %-9s R%d : no loss up to %d Hz\n', mname{j}, r, fq(end));
        else, fprintf('  %-9s R%d : last OK %5d Hz, first loss %5d Hz\n', mname{j}, r, fq(bad-1), fq(bad)); end
    end
end

fig = figure('Color', 'w', 'Position', [100 100 640 400]); hold on; grid on;
for j = 1:numel(MODES), plot(fq/MODES(j), SWm(j, :)*60/(2*pi), '-o', 'MarkerSize', 3, 'DisplayName', mname{j}); end
xlabel('Full-step equivalent rate f/k (full steps/s)'); ylabel('Speed (rpm)'); legend; title('Speed vs full-step-equivalent rate');
saveFig(fig, OUT, 'st_equiv');

fig = figure('Color', 'w', 'Position', [100 100 1100 380]);
cases = {1, 1, 6:8, 'Full step, round 1'; 2, 2, 18:20, 'Half step, round 2'};
for c = 1:2
    subplot(1, 2, c); hold on; grid on;
    st = ST{MODES == cases{c, 1}, cases{c, 2}};
    for k = cases{c, 3}
        plot(st(k).t_abs, abs(st(k).omega_filt), 'LineWidth', 1.2, 'DisplayName', sprintf('%d Hz', fq(k)));
        th = 2*pi*fq(k)/(200*cases{c, 1});
        plot([st(k).t_abs(1) st(k).t_abs(end)], [th th], 'k:', 'HandleVisibility', 'off');
    end
    xlabel('Time (s)'); ylabel('|\omega| (rad/s)'); legend; title([cases{c, 4} ' (dotted = command)']);
end
saveFig(fig, OUT, 'st_loss_time');

%% ======================= LAB 2.3  BLDC ==================================
% cursor readings from the 16 oscilloscope screenshots:
%       T_e (ms)  dX at 1/3 (ms)  dX at 2/3 (ms)  duty (%)
B = [4.240 1.340 2.820 15.99;  4.340 1.380 2.920 15.75;  4.480 1.620 2.960 15.74;
     2.550 0.920 1.680 26.80;  2.530 0.900 1.720 26.31;  2.460 0.800 1.700 27.45;
     1.840 0.670 1.210 37.54;  1.790 0.640 1.170 37.49;  1.750 0.570 1.190 38.60;  1.830 0.650 1.250 36.87;
     1.380 0.504 0.916 49.04;  1.304 0.420 0.876 49.56;  1.368 0.484 0.896 48.77;
     1.120 0.376 0.728 58.06;  1.120 0.372 0.716 59.75;  1.096 0.376 0.716 59.63];
PP = 7; KV = 1000;
fe = 1000 ./ B(:, 1); rpm = 60 * fe / PP; ph1 = 360 * B(:, 2) ./ B(:, 1); ph2 = 360 * B(:, 3) ./ B(:, 1); du = B(:, 4);
fprintf('\n===== Lab 2.3 =====\nPhase shift = %.1f +/- %.1f deg and %.1f +/- %.1f deg\n', mean(ph1), std(ph1, 1), mean(ph2), std(ph2, 1));
p = polyfit(du, fe, 1); Rc = corrcoef(du, fe); R2 = Rc(1, 2)^2;
fprintf('f_e = %.2f*D %+.1f Hz (R^2 = %.3f)\n', p(1), p(2), R2);
fig = figure('Color', 'w', 'Position', [100 100 1100 400]);
subplot(1, 2, 1); plot(du, fe, 'o', [10 65], polyval(p, [10 65]), 'k:'); grid on;
xlabel('Measured PWM duty (%)'); ylabel('Electrical frequency f_e (Hz)'); title('BEMF frequency vs duty');
legend('Measured', sprintf('Fit: f = %.2f D %+.1f', p(1), p(2)), 'Location', 'northwest');
subplot(1, 2, 2); plot(du, rpm, 'o', [10 65], KV*12*[10 65]/100, 'r--'); grid on;
xlabel('Measured PWM duty (%)'); ylabel('Speed (rpm)'); title('Mechanical speed vs duty');
legend('From BEMF: 60 f_e / 7', 'Ideal: KV \cdot V_{bus} \cdot D', 'Location', 'northwest');
saveFig(fig, OUT, 'bldc_speed');

fprintf('\nDone. Figures saved in ./%s\n', OUT);

%% ---------------------------- helpers -----------------------------------
function s = fLabel(F)
    if F >= 1000, s = sprintf('%g kHz', F/1000); else, s = sprintf('%g Hz', F); end
end
function saveFig(fig, folder, name)
    file = fullfile(folder, [name '.png']);
    try, theme(fig, 'light'); catch, end      % white background even if MATLAB uses dark mode (R2025a+)
    if exist('exportgraphics', 'file'), exportgraphics(fig, file, 'Resolution', 200);
    else, print(fig, file, '-dpng', '-r200'); end
end
