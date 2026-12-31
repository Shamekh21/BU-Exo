%% RUN_KNEE_MODELS  Build and run the BU-Exo knee model in Simulink and in Simscape,
%  then compare both with MATLAB/A1_Exo_Knee_Control_Sim.m (results/A1_control_results.csv).
%  Needs: MATLAB + Simulink (+ Simscape for the second model). Writes results/ here.
clear; close all;
here = fileparts(mfilename('fullpath'));
addpath(here);  outDir = fullfile(here, 'results');
if ~exist(outDir, 'dir'), mkdir(outDir); end
S  = knee_sl_params();
A1 = readmatrix(fullfile(here, '..', 'MATLAB', 'results', 'A1_control_results.csv'));
M  = knee_block_mirror();                     % plain-code copy of the block diagram
plants = {'simulink', 'simscape'};
if ~license('test', 'Simscape') || isempty(ver('simscape'))
    plants = {'simulink'};  fprintf('Simscape not found: only the Simulink model is run.\n');
end
fid = fopen(fullfile(outDir, 'knee_models_summary.csv'), 'w');
fprintf(fid, 'model,tracking_rms_deg,detection_ms,lock_hold_range_deg,max_diff_vs_A1_deg,max_diff_before_fault_deg\n');
fig = figure('Color', 'w', 'Position', [80 80 1100 700]);
subplot(2,1,1); hRef = plot(S.t, rad2deg(S.qr), 'k', 'LineWidth', 2.5); hold on;
hQ = gobjects(0); hT = gobjects(0); names = {};
subplot(2,1,2); hold on;
cols = {[0.094 0.475 0.427], [0.949 0.478 0.396]};
for i = 1:numel(plants)
    try
        mdl = build_knee_model(plants{i});
        out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
    catch err
        fprintf(2, '\n%s model failed: %s\n', upper(plants{i}), err.message);
        plants{i} = [plants{i} ' (failed)'];  continue
    end
    t = out.sl_t(:);  q = out.sl_q(:);  tau = out.sl_tau(:);  mode = out.sl_mode(:);
    r = metrics(t, q, mode, S, A1);
    fprintf('\n=== %s model ===\n', upper(plants{i}));
    fprintf('Tracking RMS before fault : %.2f deg   (A1 MATLAB: 0.37 deg)\n', r.rms);
    fprintf('Fault detection time      : %.0f ms    (A1 MATLAB: 30 ms)\n', r.det);
    fprintf('Knee held in safe lock    : %.2f deg   (A1 MATLAB: 0.84 deg)\n', r.hold);
    fprintf('Max difference vs A1 knee : %.3f deg at t = %.3f s (before the fault: %.4f deg)\n', r.diff, r.tdiff, r.diffPre);
    fprintf(fid, '%s,%.4f,%.1f,%.4f,%.4f,%.4f\n', plants{i}, r.rms, r.det, r.hold, r.diff, r.diffPre);
    subplot(2,1,1); hQ(end+1) = plot(t, rad2deg(q), '--', 'Color', cols{i}, 'LineWidth', 1.6);
    subplot(2,1,2); hT(end+1) = plot(t, tau, 'Color', cols{i}, 'LineWidth', 1.2);
    names{end+1} = [upper(plants{i}(1)) plants{i}(2:end)];
    % pictures of the block diagram (PNG for slides, PDF vector for the report)
    try
        print(['-s' mdl], '-dpng', '-r200', fullfile(outDir, [mdl '_diagram.png']));
        print(['-s' mdl], '-dpdf', fullfile(outDir, [mdl '_diagram.pdf']));
    catch err, fprintf('Note: diagram picture not saved (%s)\n', err.message);
    end
    % time series for the animation video
    TS = [t rad2deg(q) tau mode interp1(S.t, rad2deg(S.qr), t) interp1(S.t, S.tauBio, t)];
    fidT = fopen(fullfile(outDir, [mdl '_timeseries.csv']), 'w');
    fprintf(fidT, 'time_s,q_deg,tau_motor_Nm,mode,q_ref_deg,tau_required_Nm\n');
    fprintf(fidT, '%.4f,%.5f,%.5f,%d,%.5f,%.5f\n', TS');  fclose(fidT);
end
r = metrics(M.t, M.q, M.mode, S, A1);
fprintf(fid, 'plain-code mirror,%.4f,%.1f,%.4f,%.4f,%.4f\n', r.rms, r.det, r.hold, r.diff, r.diffPre);
fclose(fid);
subplot(2,1,1); xline(S.tFault, 'm:', 'Encoder fault', 'LineWidth', 1.5); grid on;
ylabel('Knee angle [deg]'); legend([hRef hQ], [{'OpenSim reference'}, names], 'Location', 'southwest');
title('BU-Exo knee: Simulink and Simscape models with the encoder-fault safety lock');
subplot(2,1,2); hB = plot(S.t, S.tauBio, 'k', 'LineWidth', 1.5); hL = yline(S.Tmax, 'r:'); yline(-S.Tmax, 'r:');
grid on; xlabel('Time [s]'); ylabel('Torque [N.m]');
legend([hT hB hL], [cellfun(@(c) [c ' motor torque'], names, 'UniformOutput', false), {'Required (OpenSim)', 'Actuator limit 115 N.m'}], 'Location', 'southwest');
exportgraphics(fig, fullfile(outDir, 'knee_simulink_simscape.png'), 'Resolution', 150);
fprintf('\nSaved in results/: knee_simulink_simscape.png, knee_models_summary.csv, *_diagram.png/.pdf, *_timeseries.csv\n');

function r = metrics(t, q, mode, S, A1)
% A1 stores the knee angle at the END of each 1 ms step; Simulink logs the START.
qEnd = interp1(t, q, t + S.dt, 'linear', 'extrap');
pre  = t < S.tFault;
qr   = interp1(S.t, S.qr, t);
r.rms  = sqrt(mean(rad2deg(qEnd(pre) - qr(pre)).^2));
r.det  = 1000*(t(find(mode > 0.5, 1)) - S.tFault);
post   = t > S.tFault + 0.3;
r.hold = max(rad2deg(q(post))) - min(rad2deg(q(post)));
qa = interp1(t, qEnd, A1(:,1));  ok = ~isnan(qa);
dq = abs(rad2deg(qa) - A1(:,4));  dq(~ok) = 0;
[r.diff, kmax] = max(dq);  r.tdiff = A1(kmax,1);
r.diffPre = max(dq(A1(:,1) < S.tFault));
end
