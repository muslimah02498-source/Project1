function failures = run_all_tests()
%RUN_ALL_TESTS Run the whole test suite.
%
%   run_all_tests
%   failures = run_all_tests()
%
%   From this directory, or the project root:
%       matlab -batch "cd tests; run_all_tests"
%
%   Returns the number of failures and prints a per-test summary. Under
%   -batch, a non-zero return makes MATLAB exit non-zero, so this gates CI
%   without any extra wiring.

    here = fileparts(mfilename('fullpath'));
    addpath(here);
    addpath(fileparts(here));
    addpath(fullfile(fileparts(here), 'lib'));

    suites = { @test_transforms
               @test_priority_queue
               @test_geometry
               @test_planners
               @test_comm_quality
               @test_formation_sim };

    total    = 0;
    failures = 0;
    t0 = tic;

    fprintf('\n=== UAV formation / path-planning test suite ===\n\n');

    for s = 1:numel(suites)
        name = func2str(suites{s});
        fprintf('%s\n', name);

        cases = suites{s}();

        for c = 1:numel(cases)
            total = total + 1;
            label = cases(c).name;
            try
                cases(c).fn();
                fprintf('  [pass] %s\n', label);
            catch err
                failures = failures + 1;
                fprintf('  [FAIL] %s\n         %s\n', label, err.message);
            end
        end
        fprintf('\n');
    end

    fprintf('=== %d/%d passed, %d failed (%.2f s) ===\n\n', ...
            total - failures, total, failures, toc(t0));

    % Raise only when the caller is not capturing the count, so
    % `matlab -batch "run_all_tests"` exits non-zero for CI while
    % `n = run_all_tests()` still just returns the number.
    if failures > 0 && nargout == 0
        error('run_all_tests:failures', '%d test(s) failed.', failures);
    end
end
