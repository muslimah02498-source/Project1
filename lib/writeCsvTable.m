function writeCsvTable(filename, headers, data)
%WRITECSVTABLE Write a table to CSV without the MATLAB table class.
%
%   writeCsvTable(filename, headers, data)
%
%   HEADERS is a 1-by-C cell array of column-name strings. DATA is an
%   R-by-C cell array whose entries are numeric scalars, logicals, or
%   char strings. Numeric values are written with %.15g so a round trip
%   through readCsvTable is lossless; NaN is written as "NaN".
%
%   Exists because Octave has no table class at all, so writetable made
%   the entire results pipeline MATLAB-only.
%
%   See also READCSVTABLE.

    if numel(headers) ~= size(data, 2)
        error('writeCsvTable:shape', ...
              'Header count (%d) does not match column count (%d).', ...
              numel(headers), size(data, 2));
    end

    fid = fopen(filename, 'w');
    if fid < 0
        error('writeCsvTable:open', 'Could not open "%s" for writing.', filename);
    end
    % Guarantee the handle is released even if a later write throws.
    cleaner = onCleanup(@() fclose(fid));

    fprintf(fid, '%s\n', strjoin(cellfun(@csvEscape, headers, ...
                                         'UniformOutput', false), ','));

    for r = 1:size(data, 1)
        cells = cell(1, size(data, 2));
        for c = 1:size(data, 2)
            cells{c} = csvEscape(formatValue(data{r, c}));
        end
        fprintf(fid, '%s\n', strjoin(cells, ','));
    end
end

function s = formatValue(v)
    if ischar(v)
        s = v;
    elseif islogical(v)
        s = sprintf('%d', v);
    elseif isempty(v)
        s = '';
    elseif isnumeric(v) && isscalar(v)
        if isnan(v)
            s = 'NaN';
        elseif isinf(v)
            if v > 0, s = 'Inf'; else, s = '-Inf'; end
        else
            s = sprintf('%.15g', v);
        end
    else
        error('writeCsvTable:type', ...
              'Cell entries must be scalar numeric, logical or char.');
    end
end

function s = csvEscape(s)
    % Quote only when the field would otherwise break the format.
    if any(s == ',') || any(s == '"') || any(s == sprintf('\n'))
        s = ['"', strrep(s, '"', '""'), '"'];
    end
end
