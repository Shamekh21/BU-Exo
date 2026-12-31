%% RUN_ALL - runs the MATLAB part of the project in the right order (MAM 433, BU-Exo)
%  1. A2_TwoLink_Leg_Lab           two-link leg: FK, IK, inverse dynamics, check vs OpenSim (A2)
%  2. A2_OpenSim_Results_Analysis  OpenSim moments and power over the gait cycle, actuator spec (A2 + A1)
%  3. A1_Exo_Knee_Control_Sim      knee impedance control + safety monitor, frozen-encoder test (A1)
%  Every script writes its figures and CSV files to MATLAB\results.
%  Then open DigitalTwin\ExoDigitalTwin.m for the live digital twin.
%  (Each script starts with "clear", so the paths are rebuilt on every line.)
run(fullfile(fileparts(mfilename('fullpath')), 'A2_TwoLink_Leg_Lab.m'));
run(fullfile(fileparts(mfilename('fullpath')), 'A2_OpenSim_Results_Analysis.m'));
run(fullfile(fileparts(mfilename('fullpath')), 'A1_Exo_Knee_Control_Sim.m'));
fprintf('\nRUN_ALL finished. Results are in %s\n', fullfile(fileparts(mfilename('fullpath')), 'results'));
