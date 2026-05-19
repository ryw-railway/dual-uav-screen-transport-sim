function gustMatrix = fc_app_gust_matrix(gustSchedule)
%FC_APP_GUST_MATRIX Convert gust schedule structs into App table data.

if isempty(gustSchedule)
    gustMatrix = zeros(0, 5);
    return;
end

if iscell(gustSchedule)
    gusts = [gustSchedule{:}];
else
    gusts = gustSchedule;
end

gustMatrix = zeros(numel(gusts), 5);
for idx = 1:numel(gusts)
    gust = gusts(idx);
    gustMatrix(idx, :) = [
        localScalarField(gust, 't_start_s', 0.0), ...
        localScalarField(gust, 't_end_s', 0.0), ...
        localVectorField(gust, 'vector_mps', [0 0 0])
    ];
end
end

function value = localScalarField(inputStruct, fieldName, defaultValue)
value = defaultValue;
if isfield(inputStruct, fieldName) && ~isempty(inputStruct.(fieldName))
    raw = inputStruct.(fieldName);
    value = double(raw(1));
end
end

function vector = localVectorField(inputStruct, fieldName, defaultValue)
vector = defaultValue;
if isfield(inputStruct, fieldName) && ~isempty(inputStruct.(fieldName))
    raw = double(inputStruct.(fieldName));
    raw = reshape(raw, 1, []);
    count = min(numel(raw), 3);
    vector = defaultValue;
    vector(1:count) = raw(1:count);
end
end
