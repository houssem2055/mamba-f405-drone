%% run_all_simulations.m
% Master MATLAB Runner for All MAMBA F405 Drone Simulation & Verification Parts
% Executes:
%   1. Parameter Initialization (init_drone_parameters)
%   2. TinyMLP & Fault Classifier Training (ai_train_and_export)
%   3. 6-DOF Quaternion Stress Simulation (drone_simulation)
%   4. LQR Optimal Control & Bode Stability Margins (lqr_and_bode_analysis)
%   5. Simulink Closed-Loop Model Build & Run (build_simulink_model)
%   6. Full Verification Suite (run_verification)

fprintf('============================================================\n');
fprintf('  MAMBA F405 Drone - Running All MATLAB Simulation Parts    \n');
fprintf('============================================================\n');

try
    fprintf('\n[1/6] Initializing Drone Parameters...\n');
    init_drone_parameters;

    fprintf('\n[2/6] Training TinyMLP & Fault Classifier...\n');
    ai_train_and_export;

    fprintf('\n[3/6] Running 6-DOF Quaternion Stress Simulation...\n');
    drone_simulation;

    fprintf('\n[4/6] Running LQR & Bode Stability Analysis...\n');
    lqr_and_bode_analysis;

    fprintf('\n[5/6] Building & Simulating Simulink Model...\n');
    build_simulink_model;

    fprintf('\n[6/6] Running Full Verification Suite...\n');
    run_verification;

    fprintf('\n============================================================\n');
    fprintf('  ALL MATLAB SIMULATION PARTS COMPLETED SUCCESSFULLY!       \n');
    fprintf('============================================================\n');
catch ME
    fprintf(2, '\n[ERROR] Simulation stopped: %s\n', ME.message);
    rethrow(ME);
end
