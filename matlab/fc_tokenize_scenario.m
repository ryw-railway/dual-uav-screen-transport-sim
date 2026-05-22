function tokens = fc_tokenize_scenario(inputValue)
%FC_TOKENIZE_SCENARIO Tokenize scenario metadata for catalog/search helpers.
%   tokens = fc_tokenize_scenario(inputValue) returns a stable cell array of
%   tokens. The default implementation has no external dependency: Chinese
%   text is split character by character, while English identifiers, numbers,
%   and underscores are kept as word tokens.
%
%   A Jieba-backed tokenizer can be introduced later by replacing this
%   function body or dispatching to an optional adapter here. Keeping the
%   tokenizer isolated avoids wiring Jieba assumptions into the catalog.

text = localScenarioText(inputValue);
if strlength(text) == 0
    tokens = {};
    return;
end

rawTokens = regexp(lower(char(text)), '[一-龥]|[a-z0-9_]+', 'match');
if isempty(rawTokens)
    tokens = {};
else
    tokens = unique(rawTokens, 'stable');
end
end

function text = localScenarioText(inputValue)
if isstruct(inputValue)
    parts = strings(0, 1);
    if isfield(inputValue, 'meta')
        meta = inputValue.meta;
        fields = {'name', 'display_name', 'description', 'preset_family', 'role', 'status'};
        for idx = 1:numel(fields)
            fieldName = fields{idx};
            if isfield(meta, fieldName) && ~isempty(meta.(fieldName))
                parts(end + 1, 1) = string(meta.(fieldName)); %#ok<AGROW>
            end
        end
    end
    if isfield(inputValue, 'vehicle') && isfield(inputValue.vehicle, 'preset')
        parts(end + 1, 1) = string(inputValue.vehicle.preset);
    end
    text = strjoin(parts, " ");
else
    text = string(inputValue);
end
end
