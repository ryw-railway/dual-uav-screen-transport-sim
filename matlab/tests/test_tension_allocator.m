function tests = test_tension_allocator
tests = functiontests(localfunctions);
end

function testAllocatorReturnsDiagnostics(testCase)
[tensions, diagnostics] = fc_allocate_tensions(1200.0, 4, 10.0, 400.0, [0.2 -0.1 0.15 -0.05]);

verifySize(testCase, tensions, [1 4]);
verifyEqual(testCase, sum(tensions), 1200.0, 'AbsTol', 1e-9);
verifyGreaterThanOrEqual(testCase, tensions, repmat(10.0, 1, 4));
verifyLessThanOrEqual(testCase, tensions, repmat(400.0, 1, 4));
verifyTrue(testCase, diagnostics.feasible);
verifyEqual(testCase, diagnostics.deficit_n, 0.0, 'AbsTol', 1e-9);
verifyEqual(testCase, diagnostics.saturated_count, 0);
end

function testAllocatorRejectsInfeasibleVerticalForce(testCase)
verifyError(testCase, @() fc_allocate_tensions(100.0, 4, 40.0, 400.0, zeros(1, 4)), ...
    'fc_allocate_tensions:infeasible');
verifyError(testCase, @() fc_allocate_tensions(2000.0, 4, 10.0, 400.0, zeros(1, 4)), ...
    'fc_allocate_tensions:infeasible');
end
