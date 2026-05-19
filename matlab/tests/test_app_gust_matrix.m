function tests = test_app_gust_matrix
tests = functiontests(localfunctions);
end

function testEmptyGustSchedule(testCase)
matrix = fc_app_gust_matrix([]);
verifySize(testCase, matrix, [0 5]);
end

function testStructArrayWithColumnVectors(testCase)
gusts(1).t_start_s = 1.0;
gusts(1).t_end_s = 2.0;
gusts(1).vector_mps = [3.5; 1.0; 0.0];
gusts(2).t_start_s = 3.0;
gusts(2).t_end_s = 4.0;
gusts(2).vector_mps = [-2.0; 1.5; 0.0];

matrix = fc_app_gust_matrix(gusts);

verifyEqual(testCase, matrix, [
    1.0 2.0 3.5 1.0 0.0
    3.0 4.0 -2.0 1.5 0.0
], 'AbsTol', 1e-12);
end

function testCellArrayWithRowVectors(testCase)
gust = struct('t_start_s', 8.0, 't_end_s', 10.0, 'vector_mps', [1.2 0.4 0.0]);
matrix = fc_app_gust_matrix({gust});

verifyEqual(testCase, matrix, [8.0 10.0 1.2 0.4 0.0], 'AbsTol', 1e-12);
end

function testMissingOrShortVectorIsPadded(testCase)
gusts(1).t_start_s = 1.0;
gusts(1).t_end_s = 2.0;
gusts(1).vector_mps = [5.0; 6.0];
gusts(2).t_start_s = 3.0;
gusts(2).t_end_s = 4.0;

matrix = fc_app_gust_matrix(gusts);

verifyEqual(testCase, matrix, [
    1.0 2.0 5.0 6.0 0.0
    3.0 4.0 0.0 0.0 0.0
], 'AbsTol', 1e-12);
end
