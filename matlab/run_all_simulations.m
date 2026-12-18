%% run_all_simulations.m
% Master MATLAB Runner for All MAMBA F405 Drone Simulation & Verification Parts

fprintf('============================================================\n');
fprintf('  MAMBA F405 Drone - Pro Full MATLAB Simulation Suite       \n');
fprintf('============================================================\n');
t_total = tic;

try
    fprintf('\n[1/7] Initializing Drone Parameters...\n');
    init_drone_parameters;

    fprintf('\n[2/7] Training TinyMLP & Fault Classifier...\n');
    ai_train_and_export;

    fprintf('\n[3/7] Running 6-DOF Quaternion Stress Simulation...\n');
    drone_simulation;

    fprintf('\n[4/7] Running LQR & Bode Stability Analysis...\n');
    lqr_and_bode_analysis;

    fprintf('\n[5/7] Building & Simulating Simulink Model...\n');
    build_simulink_model;

    fprintf('\n[6/7] Running C-vs-MATLAB SIL Equivalence Verification...\n');
    verify_c_vs_matlab_sil;

    fprintf('\n[7/7] Running Full Verification Suite...\n');
    run_verification;

    fprintf('\n============================================================\n');
    fprintf('  ALL 7 MATLAB SIMULATION PARTS PASSED IN %.2f SECONDS!     \n', toc(t_total));
    fprintf('============================================================\n');
catch ME
    fprintf(2, '\n[ERROR] Simulation stopped: %s\n', ME.message);
    rethrow(ME);
end
