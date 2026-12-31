function mdl = build_knee_model(plant)
%BUILD_KNEE_MODEL  Builds the BU-Exo knee model in Simulink by code.
%   build_knee_model('simulink')  -> buexo_knee_simulink.slx  (plant from Simulink blocks)
%   build_knee_model('simscape')  -> buexo_knee_simscape.slx  (plant as a Simscape network)
%
%   Chain (same as MATLAB/A1_Exo_Knee_Control_Sim.m):
%   OpenSim reference -> impedance controller (Kp, Kd + feedforward) -> safety monitor
%   (encoder vs IMU, 5 deg for 10 ms, latched safe lock) -> saturation +-Tmax
%   -> motor current-loop lag -> knee joint (J, b, end stops) with the gait load d(t).
%   The encoder freezes at t = tFault, exactly like the A1 script.
if nargin < 1, plant = 'simulink'; end
plant = lower(plant);
knee_sl_params();
here = fileparts(mfilename('fullpath'));
mdl  = ['buexo_knee_' plant];
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);  open_system(mdl);
set_param(mdl, 'Solver', 'ode4', 'FixedStep', 'dt', 'StopTime', 'Tend');
A = @(type, name, pos, varargin) add_block(type, [mdl '/' name], 'Position', pos, varargin{:});
L = @(a, b) add_line(mdl, a, b, 'autorouting', 'on');
FW = @(name, var, pos) A('simulink/Sources/From Workspace', name, pos, 'VariableName', var, ...
        'SampleTime', 'dt', 'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value');

%% ---------- 1. reference and load from OpenSim
FW('q_ref',     'ts_qr',     [30  40 110  70]);
FW('qd_ref',    'ts_qrd',    [30 100 110 130]);
FW('qdd_ref',   'ts_qrdd',   [30 160 110 190]);
FW('gait_load', 'ts_d',      [30 220 110 250]);
FW('tau_bio',   'ts_tauBio', [30 280 110 310]);
A('simulink/Sources/Clock', 'Clock', [30 360 60 390]);

%% ---------- 2. sensors: encoder (freezes at tFault) and IMU (noisy)
A('simulink/Sources/Constant', 'tFault', [100 420 140 440], 'Value', 'tFault - dt/2');
A('simulink/Sources/Constant', 'tFreeze', [100 480 140 500], 'Value', 'tFault + dt/2');
A('simulink/Logic and Bit Operations/Relational Operator', 'freeze_now', [180 470 210 510], 'Operator', '>');
A('simulink/Logic and Bit Operations/Relational Operator', 'after_fault', [180 360 210 440], 'Operator', '>=');
A('simulink/Signal Routing/Switch', 'Encoder_freeze', [330 460 370 520], 'Criteria', 'u2 ~= 0');
A('simulink/Discrete/Unit Delay', 'Enc_hold', [330 540 370 570], 'SampleTime', 'dt', 'InitialCondition', 'qr0', 'Orientation', 'left');
A('simulink/User-Defined Functions/Fcn', 'IMU_noise', [100 600 200 630], 'Expr', 'imuAmp*sin(2*pi*13*u(1)+0.7)');
A('simulink/Math Operations/Sum', 'IMU_angle', [250 600 270 640], 'Inputs', '++');

%% ---------- 3. safety monitor (redundant sensing, ISO 14971 hazard 1)
A('simulink/Math Operations/Sum', 'Enc_minus_IMU', [420 580 440 620], 'Inputs', '+-');
A('simulink/User-Defined Functions/Fcn', 'Mismatch_gt_5deg', [520 585 600 615], 'Expr', 'abs(u(1)) > thr');
A('simulink/Math Operations/Sum', 'Cnt_plus_dt', [620 640 640 680], 'Inputs', '++');
A('simulink/Sources/Constant', 'dt_const', [560 660 590 680], 'Value', 'dt');
A('simulink/Math Operations/Product', 'Cnt_reset', [680 590 710 650]);
A('simulink/Discrete/Unit Delay', 'Cnt_prev', [680 690 720 720], 'SampleTime', 'dt', 'InitialCondition', '0', 'Orientation', 'left');
A('simulink/User-Defined Functions/Fcn', 'Cnt_ge_10ms', [740 600 820 630], 'Expr', 'u(1) >= thrTime');
A('simulink/Math Operations/MinMax', 'Latch_OR', [840 600 870 640], 'Function', 'max', 'Inputs', '2');
A('simulink/Discrete/Unit Delay', 'Mode_prev', [840 670 880 700], 'SampleTime', 'dt', 'InitialCondition', '0', 'Orientation', 'left');
A('simulink/Signal Routing/Switch', 'Lock_angle', [940 700 980 760], 'Criteria', 'u2 > Threshold', 'Threshold', '0.5');
A('simulink/Discrete/Unit Delay', 'Lock_prev', [940 780 980 810], 'SampleTime', 'dt', 'InitialCondition', '0', 'Orientation', 'left');

%% ---------- 4. controller: normal (impedance + feedforward) and safe lock
A('simulink/Math Operations/Sum', 'e', [420 40 440 80], 'Inputs', '+-');
A('simulink/Math Operations/Gain', 'Kp', [470 45 520 75], 'Gain', 'Kp');
A('simulink/Signal Routing/Switch', 'Vel_after_fault', [330 140 370 200], 'Criteria', 'u2 ~= 0');
A('simulink/Sources/Constant', 'zero', [270 175 290 195], 'Value', '0');
A('simulink/Math Operations/Sum', 'ed', [420 110 440 150], 'Inputs', '+-');
A('simulink/Math Operations/Gain', 'Kd', [470 115 520 145], 'Gain', 'Kd');
A('simulink/Math Operations/Gain', 'J_ff', [180 160 230 190], 'Gain', 'J');
A('simulink/Math Operations/Gain', 'b_ff', [180 100 230 130], 'Gain', 'b');
A('simulink/Math Operations/Sum', 'Model_ff', [270 220 290 270], 'Inputs', '+++');
A('simulink/Math Operations/Gain', 'ff_gain', [470 225 520 255], 'Gain', 'ffGain');
A('simulink/Math Operations/Sum', 'tau_normal', [580 60 600 260], 'Inputs', '+++');
% safe state: 3*Kp*(qHold - qImu) - 4*Kd*qd + ffGain*d
A('simulink/Math Operations/Sum', 'e_lock', [1020 700 1040 740], 'Inputs', '+-');
A('simulink/Math Operations/Gain', '3Kp', [1070 705 1120 735], 'Gain', '3*Kp');
A('simulink/Math Operations/Gain', '4Kd', [1070 760 1120 790], 'Gain', '-4*Kd');
A('simulink/Math Operations/Gain', 'ff_d', [1070 820 1120 850], 'Gain', 'ffGain');
A('simulink/Math Operations/Sum', 'tau_lock', [1160 700 1180 860], 'Inputs', '+++');
A('simulink/Signal Routing/Switch', 'Mode_switch', [1220 80 1260 140], 'Criteria', 'u2 > Threshold', 'Threshold', '0.5');
A('simulink/Discontinuities/Saturation', 'Actuator_limit', [1300 95 1340 125], 'UpperLimit', 'Tmax', 'LowerLimit', '-Tmax');
A('simulink/Discrete/Zero-Order Hold', 'ZOH_1kHz', [1370 95 1410 125], 'SampleTime', 'dt');
% motor current-loop lag: tauM[k] = tauM[k-1] + (dt/tauAct)*(tauCmd - tauM[k-1])
A('simulink/Math Operations/Sum', 'Lag_err', [1440 90 1460 130], 'Inputs', '+-');
A('simulink/Math Operations/Gain', 'dt_over_tauAct', [1480 95 1530 125], 'Gain', 'aLag');
A('simulink/Math Operations/Sum', 'tau_motor', [1560 90 1580 130], 'Inputs', '++');
A('simulink/Discrete/Unit Delay', 'tauM_prev', [1480 160 1520 190], 'SampleTime', 'dt', 'InitialCondition', '0', 'Orientation', 'left');

%% ---------- 5. plant
if strcmp(plant, 'simulink')
    A('simulink/Math Operations/Sum', 'Torque_sum', [1640 90 1660 170], 'Inputs', '+--+');
    A('simulink/Math Operations/Gain', 'inv_J', [1690 115 1740 145], 'Gain', '1/J');
    A('simulink/Continuous/Integrator', 'Int_qdd', [1770 115 1810 145], 'InitialCondition', 'qrd0');
    A('simulink/Continuous/Integrator', 'Int_qd', [1840 115 1880 145], 'InitialCondition', 'qr0');
    A('simulink/Math Operations/Gain', 'Damping_b', [1690 190 1740 220], 'Gain', 'b', 'Orientation', 'left');
    A('simulink/Signal Routing/Mux', 'Mux_q_qd', [1900 200 1905 250], 'Inputs', '2');
    A('simulink/User-Defined Functions/Fcn', 'End_stops', [1690 260 1830 290], 'Orientation', 'left', ...
      'Expr', '(u(1)<qMin)*(-Ks*(u(1)-qMin)-Bs*u(2)) + (u(1)>qMax)*(-Ks*(u(1)-qMax)-Bs*u(2))');
    L('tau_motor/1', 'Torque_sum/1');  L('gait_load/1', 'Torque_sum/2');
    L('Damping_b/1', 'Torque_sum/3');  L('End_stops/1', 'Torque_sum/4');
    L('Torque_sum/1', 'inv_J/1');  L('inv_J/1', 'Int_qdd/1');  L('Int_qdd/1', 'Int_qd/1');
    L('Int_qdd/1', 'Damping_b/1');
    L('Int_qd/1', 'Mux_q_qd/1');  L('Int_qdd/1', 'Mux_q_qd/2');  L('Mux_q_qd/1', 'End_stops/1');
    qSrc = 'Int_qd/1';  qdSrc = 'Int_qdd/1';
else
    addpath(here);
    if ~exist(fullfile(here, 'BUExo_lib.slx'), 'file')
        cd0 = pwd; cd(here); ssc_build('BUExo'); cd(cd0);
    end
    load_system('BUExo_lib');
    % Simscape names the library block after the first comment line of the .ssc file
    % ("Knee Actuated Joint (BU-Exo)"), so find it instead of guessing the name.
    lb = find_system('BUExo_lib', 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Regexp', 'on', 'Name', 'Knee');
    lb = setdiff(lb, {'BUExo_lib'});
    if isempty(lb), error('KneeActuatedJoint block not found in BUExo_lib. Delete BUExo_lib.slx and run again.'); end
    A(lb{1}, 'Knee_joint', [1700 80 1800 200]);
    for pv = {'b','b'; 'qMin','qMin'; 'qMax','qMax'; 'Ks','Ks'; 'Bs','Bs'; 'q0','qr0'}'
        trySet([mdl '/Knee_joint'], pv{1}, pv{2});
    end
    A('fl_lib/Mechanical/Rotational Elements/Inertia', 'Shank_inertia_J', [1700 260 1740 300]);
    trySet([mdl '/Shank_inertia_J'], 'inertia', 'J');
    A('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', 'Thigh_ground', [1860 260 1900 300]);
    A('nesl_utility/Solver Configuration', 'Solver_config', [1600 260 1650 300]);
    A('nesl_utility/Simulink-PS Converter', 'S2PS_tau', [1620 90 1650 120]);
    A('nesl_utility/Simulink-PS Converter', 'S2PS_d', [1620 150 1650 180]);
    A('nesl_utility/PS-Simulink Converter', 'PS2S_q', [1840 90 1870 120]);
    A('nesl_utility/PS-Simulink Converter', 'PS2S_w', [1840 150 1870 180]);
    trySet([mdl '/S2PS_tau'], 'Unit', 'N*m');  trySet([mdl '/S2PS_d'], 'Unit', 'N*m');
    trySet([mdl '/PS2S_q'], 'Unit', 'rad');    trySet([mdl '/PS2S_w'], 'Unit', 'rad/s');
    % start the joint with the reference speed, like the Simulink plant (otherwise a 2 deg start-up transient)
    trySet([mdl '/Knee_joint'], 'w', 'qrd0');  trySet([mdl '/Knee_joint'], 'w_specify', 'on');
    trySet([mdl '/Knee_joint'], 'w_priority', 'High');
    trySet([mdl '/Solver_config'], 'UseLocalSolver', 'on');
    trySet([mdl '/Solver_config'], 'LocalSolverSampleTime', 'dt');
    L('tau_motor/1', 'S2PS_tau/1');  L('gait_load/1', 'S2PS_d/1');
    pc = @(b) get_param([mdl '/' b], 'PortHandles');
    K = pc('Knee_joint');  I = pc('Shank_inertia_J');  G = pc('Thigh_ground');  SC = pc('Solver_config');
    T1 = pc('S2PS_tau');  T2 = pc('S2PS_d');  Q = pc('PS2S_q');  W = pc('PS2S_w');
    fprintf('Knee_joint ports: %d left, %d right (expect 3 and 3)\n', numel(K.LConn), numel(K.RConn));
    add_line(mdl, K.LConn(1), I.LConn(1));          % R  - shank inertia
    add_line(mdl, K.LConn(1), SC.RConn(1));         % solver configuration on the network
    add_line(mdl, K.RConn(1), G.LConn(1));          % C  - thigh (ground)
    add_line(mdl, T1.RConn(1), K.LConn(2));         % tau
    add_line(mdl, T2.RConn(1), K.LConn(3));         % dload
    add_line(mdl, K.RConn(2), Q.LConn(1));          % q
    add_line(mdl, K.RConn(3), W.LConn(1));          % w
    % The local Simscape solver makes q and w depend on this step's torque (direct feedthrough),
    % which closes an algebraic loop through the controller. A 1 ms Unit Delay gives the controller
    % the knee state at the start of the step, the same as the Simulink plant and the A1 script.
    A('simulink/Discrete/Unit Delay', 'q_sample', [1900 90 1940 120], 'SampleTime', 'dt', 'InitialCondition', 'qr0');
    A('simulink/Discrete/Unit Delay', 'w_sample', [1900 150 1940 180], 'SampleTime', 'dt', 'InitialCondition', 'qrd0');
    L('PS2S_q/1', 'q_sample/1');  L('PS2S_w/1', 'w_sample/1');
    qSrc = 'q_sample/1';  qdSrc = 'w_sample/1';
end

%% ---------- 6. wiring of sensors, monitor and controller
L('Clock/1', 'after_fault/1');  L('tFault/1', 'after_fault/2');
L('Clock/1', 'freeze_now/1');  L('tFreeze/1', 'freeze_now/2');
L('Enc_hold/1', 'Encoder_freeze/1');  L('freeze_now/1', 'Encoder_freeze/2');  L(qSrc, 'Encoder_freeze/3');
L('Encoder_freeze/1', 'Enc_hold/1');
L('Clock/1', 'IMU_noise/1');  L(qSrc, 'IMU_angle/1');  L('IMU_noise/1', 'IMU_angle/2');
L('Encoder_freeze/1', 'Enc_minus_IMU/1');  L('IMU_angle/1', 'Enc_minus_IMU/2');
L('Enc_minus_IMU/1', 'Mismatch_gt_5deg/1');
L('Cnt_prev/1', 'Cnt_plus_dt/1');  L('dt_const/1', 'Cnt_plus_dt/2');
L('Mismatch_gt_5deg/1', 'Cnt_reset/1');  L('Cnt_plus_dt/1', 'Cnt_reset/2');
L('Cnt_reset/1', 'Cnt_prev/1');  L('Cnt_reset/1', 'Cnt_ge_10ms/1');
L('Mode_prev/1', 'Latch_OR/1');  L('Cnt_ge_10ms/1', 'Latch_OR/2');  L('Latch_OR/1', 'Mode_prev/1');
L('Lock_prev/1', 'Lock_angle/1');  L('Mode_prev/1', 'Lock_angle/2');  L('IMU_angle/1', 'Lock_angle/3');
L('Lock_angle/1', 'Lock_prev/1');
L('q_ref/1', 'e/1');  L('Encoder_freeze/1', 'e/2');  L('e/1', 'Kp/1');
L('zero/1', 'Vel_after_fault/1');  L('after_fault/1', 'Vel_after_fault/2');  L(qdSrc, 'Vel_after_fault/3');
L('qd_ref/1', 'ed/1');  L('Vel_after_fault/1', 'ed/2');  L('ed/1', 'Kd/1');
L('qdd_ref/1', 'J_ff/1');  L('qd_ref/1', 'b_ff/1');
L('J_ff/1', 'Model_ff/1');  L('b_ff/1', 'Model_ff/2');  L('gait_load/1', 'Model_ff/3');
L('Model_ff/1', 'ff_gain/1');
L('Kp/1', 'tau_normal/1');  L('Kd/1', 'tau_normal/2');  L('ff_gain/1', 'tau_normal/3');
L('Lock_angle/1', 'e_lock/1');  L('IMU_angle/1', 'e_lock/2');  L('e_lock/1', '3Kp/1');
L(qdSrc, '4Kd/1');  L('gait_load/1', 'ff_d/1');
L('3Kp/1', 'tau_lock/1');  L('4Kd/1', 'tau_lock/2');  L('ff_d/1', 'tau_lock/3');
L('tau_lock/1', 'Mode_switch/1');  L('Latch_OR/1', 'Mode_switch/2');  L('tau_normal/1', 'Mode_switch/3');
L('Mode_switch/1', 'Actuator_limit/1');  L('Actuator_limit/1', 'ZOH_1kHz/1');
L('ZOH_1kHz/1', 'Lag_err/1');  L('tauM_prev/1', 'Lag_err/2');  L('Lag_err/1', 'dt_over_tauAct/1');
L('dt_over_tauAct/1', 'tau_motor/1');  L('tauM_prev/1', 'tau_motor/2');  L('tau_motor/1', 'tauM_prev/1');

%% ---------- 7. logging
A('simulink/Sinks/To Workspace', 'log_q',    [1960  40 2040  70], 'VariableName', 'sl_q',    'SaveFormat', 'Array');
A('simulink/Sinks/To Workspace', 'log_tau',  [1960  80 2040 110], 'VariableName', 'sl_tau',  'SaveFormat', 'Array');
A('simulink/Sinks/To Workspace', 'log_mode', [1960 120 2040 150], 'VariableName', 'sl_mode', 'SaveFormat', 'Array');
A('simulink/Sinks/To Workspace', 'log_t',    [1960 160 2040 190], 'VariableName', 'sl_t',    'SaveFormat', 'Array');
A('simulink/Sinks/Scope', 'Scope_knee', [1960 220 2000 260], 'NumInputPorts', '2');
L(qSrc, 'log_q/1');  L('tau_motor/1', 'log_tau/1');  L('Latch_OR/1', 'log_mode/1');  L('Clock/1', 'log_t/1');
L(qSrc, 'Scope_knee/1');  L('q_ref/1', 'Scope_knee/2');
for v = {'log_q', 'log_tau', 'log_mode', 'log_t'}, set_param([mdl '/' v{1}], 'SampleTime', 'dt'); end

save_system(mdl, fullfile(here, [mdl '.slx']));
fprintf('Saved %s.slx\n', mdl);
end

function trySet(blk, p, v)
try, set_param(blk, p, v);
catch err, fprintf('Note: could not set %s on %s (%s). Default kept.\n', p, blk, err.message);
end
end
