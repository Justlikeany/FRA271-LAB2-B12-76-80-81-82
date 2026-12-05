function MotorXploer_Lab32_StepperAutoRun()
%MOTORXPLOER_LAB32_STEPPERAUTORUN  Automated Lab 3.2 Stepper Motor sweep on MotorXploer.slx
%
%   Put this file next to MotorXploer.slx and run from the Command Window:
%       >> MotorXploer_Lab32_StepperAutoRun
%
%   For each microstepping mode (Full-Step, Half-Step, 1/4, 1/8, 1/16, 1/32)
%   and round (1..3), it sets M0/M1/M2/DIR/EN (while holding DC PWM = 0),
%   starts the model once, sweeps Stepper Frequency from 0 to 13000 Hz,
%   sets Stepper Frequency = 0 and EN = 1 (disable), stops the model,
%   slices exact windows of 'filter angular velocity' and
%   'Stepper Frequency (echo)', saves the round to a .mat file, then rests.
%
%   Everything runs from MotorXploer.slx in memory only; the .slx file on
%   disk is never saved or modified.
%
%   Safety: Ctrl+C or any error forces PWM Range = 0, Stepper Frequency = 0,
%   and EN = 1 (disable), streams it to the board, stops the simulation, and
%   saves any completed steps (*_PARTIAL.mat). If the model can no longer
%   stream, a stop packet is written straight to the serial port as fallback.

%% ========================= CONFIGURATION (edit here) =========================
cfg = struct();

% --- Model & block paths ------------------------------------------------------
cfg.ModelName    = 'MotorXploer';
cfg.ModelDir     = fileparts(mfilename('fullpath'));              % folder holding MotorXploer.slx
cfg.BlkPWM       = 'MotorXploer/PWM Range';                       % kept at 0 (DC motor off)
cfg.BlkMotorFreq = 'MotorXploer/Motor Frequency';                 % read for fallback Tx packet
cfg.BlkStepFreq  = 'MotorXploer/Stepper Frequency';               % Constant: stepper frequency [Hz]
cfg.BlkStepSat   = 'MotorXploer/Saturation2';                     % Saturation after Stepper Frequency
cfg.BlkM0        = 'MotorXploer/M0';                              % DRV8825 MODE0
cfg.BlkM1        = 'MotorXploer/M1';                              % DRV8825 MODE1
cfg.BlkM2        = 'MotorXploer/M2';                              % DRV8825 MODE2
cfg.BlkDir       = 'MotorXploer/DIR';                             % 1 = CW, 0 = CCW
cfg.BlkEn        = 'MotorXploer/EN';                              % 0 = enable, 1 = disable
cfg.BlkRx        = 'MotorXploer/Host Serial Rx1';                 % board -> host packet
cfg.BlkSetup     = 'MotorXploer/Host Serial Setup';               % holds the serial port name
cfg.BlkFilter    = ['MotorXploer/Digital' newline 'Filter Design']; % Digital Filter Design block

% --- Logged signals (2 signals requested) -------------------------------------
cfg.Signals = struct( ...
    'field', {'omega_filt',              'step_freq_echo'}, ...
    'name',  {'filter angular velocity', 'Stepper Frequency (echo)'}, ...
    'block', {cfg.BlkFilter,             cfg.BlkRx}, ...
    'port',  {1,                         6}, ...
    'unit',  {'rad/s',                   'Hz'});

% --- Stepper modes (DRV8825 Truth Table, exact order) -------------------------
%   M0 | M1 | M2 | Mode
%    0 |  0 |  0 | Full-Step
%    1 |  0 |  0 | Half-Step (1/2)
%    0 |  1 |  0 | Micro-Step 1/4
%    1 |  1 |  0 | Micro-Step 1/8
%    0 |  0 |  1 | Micro-Step 1/16
%    1 |  0 |  1 | Micro-Step 1/32
cfg.Modes = struct( ...
    'name', {'Full-Step', 'Half-Step', 'Micro-Step 1/4', 'Micro-Step 1/8', 'Micro-Step 1/16', 'Micro-Step 1/32'}, ...
    'tag',  {'FullStep',  'HalfStep',  'Micro1_4',       'Micro1_8',       'Micro1_16',       'Micro1_32'}, ...
    'div',  {1,           2,           4,                8,                16,                32}, ...
    'M0',   {0,           1,           0,                1,                0,                 1}, ...
    'M1',   {0,           0,           1,                1,                0,                 0}, ...
    'M2',   {0,           0,           0,                0,                1,                 1});

% --- Test matrix --------------------------------------------------------------
cfg.NumRounds    = 3;                 % repeat 3 times per mode
cfg.FreqList_Hz  = 0:500:13000;       % frequency sweep [Hz] (edit step size here, e.g. 0:1000:13000)
cfg.Dir          = 1;                 % 1 = CW, 0 = CCW
cfg.EN_Enable    = 0;                 % DRV8825 active-LOW enable (0 = enable)
cfg.EN_Disable   = 1;                 % DRV8825 active-LOW enable (1 = disable)

% --- Timing [s] ---------------------------------------------------------------
cfg.StepDuration_s = 5;     % logged window per frequency step
cfg.Cooldown_s     = 60;    % motor rest (freq = 0, EN = 1) after every round
cfg.PreRoll_s      = 2;     % freq = 0 after sim start so the serial link settles
cfg.StopFlush_s    = 0.5;   % freq = 0 & EN = 1 streamed this long before stopping sim
cfg.StartTimeout_s = 60;    % model compile + serial open timeout

% --- Behaviour ----------------------------------------------------------------
cfg.OverLimitAction = 'clip';   % 'skip' | 'clip' | 'error' (if Saturation2 has a finite limit)
cfg.Resume          = true;     % skip rounds whose result file already exists
cfg.OpenScopes      = true;     % open top-level Scope blocks to watch live signals
cfg.EchoTolerance   = 2;        % warn if Stepper Frequency echo differs by more [Hz]
cfg.OutDir          = fullfile(cfg.ModelDir, 'Lab32_Stepper_Data');
%% ==============================================================================

% ---- Run state (handle object so onCleanup still sees latest values on Ctrl+C)
S = containers.Map('KeyType', 'char', 'ValueType', 'any');
S('Ts')                = NaN;
S('outVar')            = 'out';
S('freqLimit')         = Inf;
S('inRound')           = false;
S('cur')               = struct();
S('stepLog')           = emptyStepLog();
S('boardMayBeDriving') = false;
S('shutdownDone')      = false;
S('roundTimes')        = [];

cleanupObj = onCleanup(@() safeShutdown(cfg, S, 'Ctrl+C / exit'));

try
    preflight(cfg, S);
    [runs, nSkipped] = buildRunList(cfg);
    nRuns = numel(runs);

    fprintf('\n================= Lab 3.2 Stepper AutoRun: %s =================\n', cfg.ModelName);
    fprintf('Modes: %d | Rounds/mode: %d | Freq steps/round: %d (%.0f..%.0f Hz)\n', ...
        numel(cfg.Modes), cfg.NumRounds, numel(cfg.FreqList_Hz), ...
        cfg.FreqList_Hz(1), cfg.FreqList_Hz(end));
    fprintf('Rounds to run: %d   (skipped: %d)   Output: %s\n', nRuns, nSkipped, cfg.OutDir);
    if nRuns == 0
        fprintf('Nothing to run. Delete files in the output folder or set cfg.Resume = false.\n');
        safeShutdown(cfg, S, 'done');
        return
    end
    fprintf('Estimated total runtime: %s\n\n', fmtDur(remainingAfter(cfg, S, 0, nRuns)));

    tExp = tic;
    for iRun = 1:nRuns
        roundData = runRound(cfg, S, runs(iRun), iRun, nRuns);
        saveRound(cfg, runs(iRun), roundData);
        if iRun < nRuns
            cooldown(cfg, S, iRun, nRuns);
        end
    end
    fprintf('\nAll %d rounds finished in %s. Data in %s\n', nRuns, fmtDur(toc(tExp)), cfg.OutDir);
    safeShutdown(cfg, S, 'done');
catch ME
    liveLine([]);
    fprintf(2, '\n[ERROR] %s\n', ME.message);
    safeShutdown(cfg, S, 'error');
    rethrow(ME);
end
end

% ================================ Experiment flow ================================

function preflight(cfg, S)
mdl = cfg.ModelName;
slxFile = fullfile(cfg.ModelDir, [mdl '.slx']);
if ~bdIsLoaded(mdl)
    if isfile(slxFile)
        open_system(slxFile);
    else
        open_system(mdl);
    end
else
    open_system(mdl);
end

blocks = unique([{cfg.BlkPWM, cfg.BlkMotorFreq, cfg.BlkStepFreq, cfg.BlkStepSat, ...
    cfg.BlkM0, cfg.BlkM1, cfg.BlkM2, cfg.BlkDir, cfg.BlkEn, ...
    cfg.BlkRx, cfg.BlkSetup}, {cfg.Signals.block}]);
for b = 1:numel(blocks)
    if getSimulinkBlockHandle(blocks{b}) < 0
        error('Lab32:block', 'Block not found: %s (check the CONFIGURATION section).', ...
            strrep(blocks{b}, newline, '\n'));
    end
end
if ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
    error('Lab32:busy', 'Model %s is not stopped. Stop it, then run this again.', mdl);
end

if cfg.OpenScopes
    scopes = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Scope');
    for i = 1:numel(scopes)
        open_system(scopes{i});
    end
end

% Logging + real-time pacing (in memory only; the .slx is not saved)
set_param(mdl, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout', ...
    'SignalLoggingSaveFormat', 'Dataset', 'ReturnWorkspaceOutputs', 'on', ...
    'LimitDataPoints', 'off', 'EnablePacing', 'on', 'PacingRate', 1, 'StopTime', 'inf');
S('outVar') = get_param(mdl, 'ReturnWorkspaceOutputsName');
Ts = str2double(get_param(mdl, 'FixedStep'));
if ~(isfinite(Ts) && Ts > 0)
    error('Lab32:ts', 'Could not read a numeric fixed step from %s.', mdl);
end
S('Ts') = Ts;

for s = 1:numel(cfg.Signals)
    sig = cfg.Signals(s);
    ph = get_param(sig.block, 'PortHandles');
    if sig.port > numel(ph.Outport)
        error('Lab32:port', 'Block %s has no output port %d (%s).', ...
            strrep(sig.block, newline, '\n'), sig.port, sig.name);
    end
    hPort = ph.Outport(sig.port);
    hLine = get_param(hPort, 'Line');
    if hLine < 0
        error('Lab32:line', 'Block %s port %d (%s) is not connected.', ...
            strrep(sig.block, newline, '\n'), sig.port, sig.name);
    end
    set_param(hLine, 'Name', sig.name);
    set_param(hPort, 'DataLogging', 'on', ...
        'DataLoggingNameMode', 'SignalName', ...
        'DataLoggingLimitDataPoints', 'off', ...
        'DataLoggingDecimation', '1');
end

S('freqLimit') = evalNum(get_param(cfg.BlkStepSat, 'UpperLimit'));

% Safe idle state before starting
set_param(cfg.BlkPWM, 'Value', '0');
setStepper(cfg, S, 0, cfg.EN_Disable);

if ~isfolder(cfg.OutDir)
    mkdir(cfg.OutDir);
end
fprintf('Preflight OK: Ts = %g s, Stepper Frequency limit = %g Hz, logging %d signals.\n', ...
    Ts, S('freqLimit'), numel(cfg.Signals));
end

function [runList, nSkip] = buildRunList(cfg)
runList = struct('modeIdx', {}, 'modeName', {}, 'modeTag', {}, 'div', {}, ...
    'M0', {}, 'M1', {}, 'M2', {}, 'dir', {}, 'round', {}, 'file', {});
nSkip = 0;
for mi = 1:numel(cfg.Modes)
    m = cfg.Modes(mi);
    for rr = 1:cfg.NumRounds
        fname = sprintf('Mode%d_%s_R%d.mat', mi, m.tag, rr);
        if cfg.Resume && isfile(fullfile(cfg.OutDir, fname))
            nSkip = nSkip + 1;
            continue
        end
        runList(end+1) = struct( ... %#ok<AGROW>
            'modeIdx',  mi, ...
            'modeName', m.name, ...
            'modeTag',  m.tag, ...
            'div',      m.div, ...
            'M0',       m.M0, ...
            'M1',       m.M1, ...
            'M2',       m.M2, ...
            'dir',      cfg.Dir, ...
            'round',    rr, ...
            'file',     fname);
    end
end
end

function R = runRound(cfg, S, r, iR, nR)
tRound = tic;
S('cur') = r;
S('stepLog') = emptyStepLog();
freqLimit = S('freqLimit');
freqs = cfg.FreqList_Hz(:)';
nSteps = numel(freqs);

fprintf('--- [%d/%d] Mode %d: %s (M0=%d M1=%d M2=%d) | Round %d/%d ---\n', ...
    iR, nR, r.modeIdx, r.modeName, r.M0, r.M1, r.M2, r.round, cfg.NumRounds);

% Ensure DC motor is off and configure stepper mode before starting sim
set_param(cfg.BlkPWM, 'Value', '0');
set_param(cfg.BlkM0,  'Value', sprintf('%d', r.M0));
set_param(cfg.BlkM1,  'Value', sprintf('%d', r.M1));
set_param(cfg.BlkM2,  'Value', sprintf('%d', r.M2));
set_param(cfg.BlkDir, 'Value', sprintf('%d', r.dir));
setStepper(cfg, S, 0, cfg.EN_Enable);

startSim(cfg, S);
S('boardMayBeDriving') = true;           % EN = 0 (enabled) is now streaming
S('inRound') = true;
waitUntilSimTime(cfg, simNow(cfg) + cfg.PreRoll_s, '', 0);

for k = 1:nSteps
    fCmd = freqs(k);
    fApplied = fCmd;
    if fCmd > freqLimit
        switch lower(cfg.OverLimitAction)
            case 'skip'
                warning('Lab32:freqLimit', 'Freq %g Hz exceeds %g Hz limit -> skipped.', fCmd, freqLimit);
                continue
            case 'clip'
                fApplied = freqLimit;
            otherwise
                error('Lab32:freqLimit', 'Freq %g Hz exceeds %g Hz limit of %s.', fCmd, freqLimit, cfg.BlkStepSat);
        end
    end

    setStepper(cfg, S, fApplied, cfg.EN_Enable);
    t0 = simNow(cfg);
    hdr = sprintf('%-15s | Round %d/%d | Freq %5g Hz | step %2d/%d', ...
        r.modeName, r.round, cfg.NumRounds, fApplied, k, nSteps);
    etaAfterStep = (nSteps - k) * cfg.StepDuration_s + cfg.StopFlush_s ...
        + roundOverhead(cfg, S) + remainingAfter(cfg, S, iR, nR);
    waitUntilSimTime(cfg, t0 + cfg.StepDuration_s, hdr, etaAfterStep);

    sl = S('stepLog');
    sl(end+1) = struct('freq_cmd_Hz', fCmd, 'freq_applied_Hz', fApplied, ...
        't0', t0, 't1', t0 + cfg.StepDuration_s); %#ok<AGROW>
    S('stepLog') = sl;
    progressRound = r;
    progressSteps = sl;
    save(fullfile(cfg.OutDir, '_inprogress.mat'), 'progressRound', 'progressSteps');
end

% Stop stepper and disable driver (EN = 1) before stopping simulation
setStepper(cfg, S, 0, cfg.EN_Disable);
waitUntilSimTime(cfg, simNow(cfg) + cfg.StopFlush_s, '', 0);
S('boardMayBeDriving') = false;          % freq = 0 & EN = 1 have been streamed
stopSim(cfg, S);

R = extractRound(cfg, S, r, S('stepLog'), false);
S('inRound') = false;
S('roundTimes') = [S('roundTimes'), toc(tRound)];
end

function R = extractRound(cfg, S, r, steps, isPartial)
Ts = S('Ts');
simOut = evalin('base', S('outVar'));
ds = simOut.logsout;
nSig = numel(cfg.Signals);
raw = struct('note', 'Full-round logged samples (sim time). Use to re-slice windows.');
sigT = cell(1, nSig);
sigY = cell(1, nSig);
for s = 1:nSig
    el = ds.getElement(cfg.Signals(s).name);
    if isempty(el)
        error('Lab32:noSignal', 'Signal "%s" not found in logsout.', cfg.Signals(s).name);
    end
    if isa(el, 'Simulink.SimulationData.Dataset')
        el = el{1};
    end
    sigT{s} = el.Values.Time(:);
    sigY{s} = double(squeeze(el.Values.Data));
    sigY{s} = sigY{s}(:);
    raw.(['t_' cfg.Signals(s).field]) = sigT{s};
    raw.(cfg.Signals(s).field) = sigY{s};
end

nSamp = round(cfg.StepDuration_s / Ts);
tRel = (0:nSamp-1)' * Ts;
tailStart = max(0, cfg.StepDuration_s - min(2, cfg.StepDuration_s / 2));

stepTpl = struct( ...
    'mode_idx', r.modeIdx, 'mode_name', r.modeName, 'microstep_div', r.div, ...
    'M0', r.M0, 'M1', r.M1, 'M2', r.M2, 'dir', r.dir, 'round', r.round, ...
    'freq_cmd_Hz', NaN, 'freq_applied_Hz', NaN, 't', tRel, 't_abs', []);
for s = 1:nSig
    stepTpl.(cfg.Signals(s).field) = [];
end
stepTpl.echo_ok = false;

st = repmat(stepTpl, numel(steps), 1);
nBadEcho = 0;
for k = 1:numel(steps)
    st(k).freq_cmd_Hz     = steps(k).freq_cmd_Hz;
    st(k).freq_applied_Hz = steps(k).freq_applied_Hz;
    st(k).t_abs           = steps(k).t0 + tRel;
    for s = 1:nSig
        st(k).(cfg.Signals(s).field) = zohSample(sigT{s}, sigY{s}, st(k).t_abs, Ts);
    end
    tail = st(k).step_freq_echo(tRel >= tailStart);
    echoVal = median(tail, 'omitnan');
    st(k).echo_ok = abs(echoVal - steps(k).freq_applied_Hz) <= cfg.EchoTolerance;
    if ~st(k).echo_ok
        nBadEcho = nBadEcho + 1;
        fprintf(2, '   [WARN] Freq %g Hz: Stepper echo %.1f Hz vs command %g Hz - check the serial link.\n', ...
            steps(k).freq_applied_Hz, echoVal, steps(k).freq_applied_Hz);
    end
end

R.meta = struct( ...
    'model', cfg.ModelName, 'mode_idx', r.modeIdx, 'mode_name', r.modeName, ...
    'mode_tag', r.modeTag, 'microstep_div', r.div, ...
    'M0', r.M0, 'M1', r.M1, 'M2', r.M2, 'dir', r.dir, 'round', r.round, ...
    'Ts', Ts, 'step_duration_s', cfg.StepDuration_s, 'n_steps', numel(steps), ...
    'partial', isPartial, 'echo_mismatch_steps', nBadEcho, ...
    'units', {{cfg.Signals.field; cfg.Signals.unit}}, 'saved', char(datetime('now')));
R.steps = st;
R.raw = raw;
R.cfg = cfg;
end

function saveRound(cfg, r, R)
fFinal = fullfile(cfg.OutDir, r.file);
fTmp = [fFinal(1:end-4) '_tmp.mat'];
save(fTmp, '-struct', 'R', '-v7.3');
movefile(fTmp, fFinal, 'f');
deleteIfExists(fullfile(cfg.OutDir, '_inprogress.mat'));
deleteIfExists(strrep(fFinal, '.mat', '_PARTIAL.mat'));

idxFile = fullfile(cfg.OutDir, 'Lab32_Stepper_index.mat');
row = table(r.modeIdx, string(r.modeName), r.M0, r.M1, r.M2, r.dir, r.round, ...
    string(r.file), datetime('now'), R.meta.echo_mismatch_steps, 'VariableNames', ...
    {'ModeIdx', 'ModeName', 'M0', 'M1', 'M2', 'Dir', 'Round', 'File', 'Finished', 'EchoMismatchSteps'});
if isfile(idxFile)
    old = load(idxFile, 'index');
    index = [old.index; row];
else
    index = row;
end
save(idxFile, 'index');
fprintf('   Saved %s\n', fFinal);
end

function cooldown(cfg, S, iR, nR)
set_param(cfg.BlkPWM, 'Value', '0');
setStepper(cfg, S, 0, cfg.EN_Disable);
tc = tic;
etaAfter = remainingAfter(cfg, S, iR, nR) - cfg.Cooldown_s;
while true
    left = cfg.Cooldown_s - toc(tc);
    if left <= 0
        break
    end
    liveLine(sprintf('   Cooldown (Freq = 0, EN = 1): %s left | ETA remaining %s', ...
        fmtDur(left), fmtDur(left + etaAfter)));
    pause(min(1, left));
end
liveLine([]);
end

% ============================== Simulink helpers ================================

function waitUntilSimTime(cfg, target, hdr, etaAfter)
mdl = cfg.ModelName;
tw = tic;
tPrint = -Inf;
maxWall = 3 * max(target - simNow(cfg), 0) + 15;
while true
    st = get_param(mdl, 'SimulationStatus');
    if ~strcmp(st, 'running')
        error('Lab32:simStopped', ['Simulation is "%s" (expected "running"). ' ...
            'Check the serial link and the Diagnostic Viewer.'], st);
    end
    tNow = simNow(cfg);
    if tNow >= target
        break
    end
    if toc(tw) > maxWall
        error('Lab32:stall', 'Simulation time stalled at %.3f s.', tNow);
    end
    if ~isempty(hdr) && toc(tw) - tPrint >= 0.25
        tPrint = toc(tw);
        liveLine(sprintf('%s | %4.1f s left | ETA %s', hdr, target - tNow, ...
            fmtDur(etaAfter + target - tNow)));
    end
    pause(0.05);
end
if ~isempty(hdr)
    liveLine(sprintf('%s | done', hdr));
    liveLine([]);
end
end

function startSim(cfg, S)
mdl = cfg.ModelName;
evalin('base', sprintf('clear(''%s'')', S('outVar')));
set_param(mdl, 'SimulationCommand', 'start');
ts = tic;
while ~strcmp(get_param(mdl, 'SimulationStatus'), 'running')
    if toc(ts) > cfg.StartTimeout_s
        error('Lab32:start', 'Model did not reach "running" within %d s.', cfg.StartTimeout_s);
    end
    if toc(ts) > 3 && strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
        error('Lab32:start', ['Model stopped right after starting (serial port busy or ' ...
            'board unplugged?). See the Diagnostic Viewer.']);
    end
    pause(0.05);
end
end

function stopSim(cfg, S)
mdl = cfg.ModelName;
if any(strcmp(get_param(mdl, 'SimulationStatus'), {'running', 'paused'}))
    set_param(mdl, 'SimulationCommand', 'stop');
end
ts = tic;
while ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped') && toc(ts) < 30
    pause(0.05);
end
while ~evalin('base', sprintf('exist(''%s'', ''var'')', S('outVar'))) && toc(ts) < 40
    pause(0.05);
end
end

function setStepper(cfg, S, freqHz, enVal)
set_param(cfg.BlkStepFreq, 'Value', sprintf('%.10g', freqHz));
set_param(cfg.BlkEn,       'Value', sprintf('%d', round(enVal)));
if (freqHz ~= 0 || enVal == cfg.EN_Enable) && strcmp(get_param(cfg.ModelName, 'SimulationStatus'), 'running')
    S('boardMayBeDriving') = true;
end
end

function t = simNow(cfg)
t = get_param(cfg.ModelName, 'SimulationTime');
end

% ================================ Safety handler ================================

function safeShutdown(cfg, S, reason)
if S('shutdownDone')
    return
end
S('shutdownDone') = true;
liveLine([]);
mdl = cfg.ModelName;
if ~strcmp(reason, 'done')
    fprintf(2, '\n[SAFETY] %s: forcing PWM = 0, Stepper Frequency = 0, EN = 1 and stopping %s ...\n', ...
        reason, mdl);
end
try
    if bdIsLoaded(mdl)
        set_param(cfg.BlkPWM,      'Value', '0');
        set_param(cfg.BlkStepFreq, 'Value', '0');
        set_param(cfg.BlkEn,       'Value', sprintf('%d', cfg.EN_Disable));
        if strcmp(get_param(mdl, 'SimulationStatus'), 'running')
            tz = simNow(cfg);
            tw = tic;
            while strcmp(get_param(mdl, 'SimulationStatus'), 'running') ...
                    && simNow(cfg) < tz + cfg.StopFlush_s && toc(tw) < 3
                pause(0.05);
            end
            if simNow(cfg) >= tz + cfg.StopFlush_s
                S('boardMayBeDriving') = false;
            end
        end
        if ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
            stopSim(cfg, S);
        end
    end
catch err
    fprintf(2, '[SAFETY] Could not stop the model cleanly: %s\n', err.message);
end

if S('inRound') && ~isempty(S('stepLog'))
    cur = S('cur');
    try
        R = extractRound(cfg, S, cur, S('stepLog'), true);
        fPart = fullfile(cfg.OutDir, strrep(cur.file, '.mat', '_PARTIAL.mat'));
        save(fPart, '-struct', 'R', '-v7.3');
        fprintf(2, '[SAFETY] Saved %d completed step(s) of the interrupted round to %s\n', ...
            numel(S('stepLog')), fPart);
    catch err
        fprintf(2, '[SAFETY] Partial round not saved (%s). Step log: %s\n', ...
            err.message, fullfile(cfg.OutDir, '_inprogress.mat'));
    end
end
S('inRound') = false;

if S('boardMayBeDriving')
    sendStopPacketDirect(cfg, S);
end
if ~strcmp(reason, 'done')
    fprintf(2, '[SAFETY] Done. Make sure the stepper motor has stopped.\n');
end
end

function sendStopPacketDirect(cfg, S)
% Fallback when the model cannot stream stop command: write one Host Serial Tx
% packet by hand (MotorXploer/Host Serial Tx binary layout):
%   0x25 | single PWM, MotorFreq, StepperFreq | int16 M0 M1 M2 DIR EN | 0x4E
fprintf(2, '[SAFETY] Model did not confirm stop, writing stop packet straight to serial port ...\n');
try
    port = strtrim(strrep(get_param(cfg.BlkSetup, 'port'), '''', ''));
    if strcmpi(port, '<auto>') || isempty(port)
        port = strtrim(strrep(get_param(cfg.BlkSetup, 'autoport'), '''', ''));
    end
    fMotor = evalNum(get_param(cfg.BlkMotorFreq, 'Value'));
    m0  = evalNum(get_param(cfg.BlkM0,  'Value'));
    m1  = evalNum(get_param(cfg.BlkM1,  'Value'));
    m2  = evalNum(get_param(cfg.BlkM2,  'Value'));
    dir = evalNum(get_param(cfg.BlkDir, 'Value'));
    pkt = [uint8(hex2dec('25')), typecast(single([0 fMotor 0]), 'uint8'), ...
           typecast(int16([m0 m1 m2 dir cfg.EN_Disable]), 'uint8'), uint8(hex2dec('4E'))];
    sp = serialport(port, 2000000);
    for n = 1:50
        write(sp, pkt, 'uint8');
        pause(0.002);
    end
    delete(sp);
    S('boardMayBeDriving') = false;
    fprintf(2, '[SAFETY] Stop packet (PWM=0, StepperFreq=0, EN=1) sent on %s.\n', port);
catch err
    fprintf(2, ['[SAFETY] !!! Could not send stop packet (%s).\n' ...
        '[SAFETY] !!! CUT MOTOR POWER or press RESET on the Nucleo now.\n'], err.message);
end
end

% =============================== Small helpers ==================================

function s = nominalRound(cfg)
s = cfg.PreRoll_s + numel(cfg.FreqList_Hz) * cfg.StepDuration_s + cfg.StopFlush_s;
end

function s = roundOverhead(cfg, S)
rt = S('roundTimes');
if isempty(rt)
    s = 5;
else
    s = max(mean(rt) - nominalRound(cfg), 0);
end
end

function s = remainingAfter(cfg, S, iR, nR)
nLeft = nR - iR;
s = nLeft * (nominalRound(cfg) + roundOverhead(cfg, S)) + nLeft * cfg.Cooldown_s;
if iR == 0
    s = s - cfg.Cooldown_s;
end
end

function liveLine(txt)
persistent len
if isempty(len)
    len = 0;
end
if isempty(txt)
    if len > 0
        fprintf('\n');
    end
    len = 0;
    return
end
fprintf([repmat('\b', 1, len) '%s'], txt);
len = numel(txt);
end

function s = emptyStepLog()
s = struct('freq_cmd_Hz', {}, 'freq_applied_Hz', {}, 't0', {}, 't1', {});
end

function y = zohSample(t, v, tq, Ts)
[tu, ia] = unique(t, 'last');
vu = v(ia);
tq = tq + Ts * 1e-6;
y = NaN(size(tq));
if isempty(tu)
    return
elseif isscalar(tu)
    y(tq >= tu) = vu;
    return
end
idx = interp1(tu, (1:numel(tu))', tq, 'previous');
idx(tq >= tu(end)) = numel(tu);
ok = ~isnan(idx);
y(ok) = vu(idx(ok));
end

function v = evalNum(str)
v = str2double(str);
if isnan(v)
    v = evalin('base', str);
end
end

function deleteIfExists(f)
if isfile(f)
    delete(f);
end
end

function s = fmtDur(sec)
sec = max(0, round(sec));
s = sprintf('%dh %02dm %02ds', floor(sec / 3600), floor(mod(sec, 3600) / 60), mod(sec, 60));
end