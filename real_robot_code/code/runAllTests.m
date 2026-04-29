function results = runAllTests()
% RUNALLTESTS  Run every algorithmic unit test and capture pass/fail.
%
%   results = runAllTests()
%
%   Each test in tests/ writes a PNG to figures/tests/<test>.png; this
%   driver collects status and prints a one-line PASS/FAIL summary. Use
%   this to verify the ported real-robot code base offline (no physical
%   robot needed).
%
%   The list of tests covers every module touched by finalCompetition:
%     - test_raycast            (depth ray-casting against the map)
%     - test_pf_init            (particle filter -- initial localization)
%     - test_pf_tracking        (particle filter -- continuous tracking)
%     - test_ekf                (EKF predict + depth correction)
%     - test_beacon_update      (EKF beacon correction)
%     - test_optwall_classify   (Bayesian optional-wall log-odds)
%     - test_rrt_plan           (RRT planner + trajectory controller)
%     - test_init_replay        (regression: real-run init must converge
%                                to EC start when ECwaypoints are in the
%                                PF candidate set)
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    addRealRobotPaths();

    codeDir = fileparts(mfilename('fullpath'));
    outDir  = fullfile(codeDir, 'figures', 'tests');
    if ~exist(outDir, 'dir'), mkdir(outDir); end

    % cd into codeDir so tests find ../practiceMap2026_4credit.mat
    origDir = pwd;
    cd(codeDir);
    cdGuard = onCleanup(@() cd(origDir));

    tests = { ...
        'test_raycast', ...
        'test_pf_init', ...
        'test_pf_tracking', ...
        'test_ekf', ...
        'test_beacon_update', ...
        'test_optwall_classify', ...
        'test_rrt_plan', ...
        'test_init_replay'};

    results = struct();
    nPass = 0;
    nFail = 0;

    fprintf('\n========================================================\n');
    fprintf(' Running %d unit tests against real_robot_code/\n', numel(tests));
    fprintf('========================================================\n');

    for i = 1:numel(tests)
        name = tests{i};
        fprintf('\n--- [%d/%d] %s ---\n', i, numel(tests), name);
        tic;
        try
            feval(name);
            elapsed = toc;
            results.(name) = struct( ...
                'status', 'PASS', ...
                'elapsedSec', elapsed, ...
                'figure', fullfile('figures', 'tests', [name '.png']));
            nPass = nPass + 1;
            fprintf('+++ %s PASSED (%.2fs)\n', name, elapsed);
        catch me
            elapsed = toc;
            results.(name) = struct( ...
                'status', 'FAIL', ...
                'elapsedSec', elapsed, ...
                'message', me.message);
            nFail = nFail + 1;
            fprintf('!!! %s FAILED (%.2fs): %s\n', name, elapsed, me.message);
        end
    end

    fprintf('\n========================================================\n');
    fprintf(' SUMMARY: %d PASS / %d FAIL\n', nPass, nFail);
    fprintf('========================================================\n');
    names = fieldnames(results);
    for i = 1:numel(names)
        r = results.(names{i});
        if strcmp(r.status, 'PASS')
            fprintf('  [PASS] %-26s -> %s (%.2fs)\n', names{i}, r.figure, r.elapsedSec);
        else
            fprintf('  [FAIL] %-26s : %s\n', names{i}, r.message);
        end
    end
    fprintf('\n');

    if nFail > 0
        warning('runAllTests: %d test(s) failed.', nFail);
    end
end
