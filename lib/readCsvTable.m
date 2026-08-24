function [headers, data] = readCsvTable(filename)
%READCSVTABLE Read a CSV written by writeCsvTable, without the table class.
%
%   [headers, data] = readCsvTable(filename)
%
%   HEADERS is a 1-by-C cell array of column names. DATA is an R-by-C cell
%   array; fields that parse as numbers (including NaN and Inf) become
%   doubles, everything else stays char. This makes the round trip
%   writeCsvTable -> readCsvTable value-preserving.
%
%   Handles quoted fields containing commas and doubled quotes.
%
%   See also WRITECSVTABLE.

    fid = fopen(filename, 'r');
    if fid < 0
        error('readCsvTable:open', 'Could not open "%s" for reading.', filename);
    end
    cleaner = onCleanup(@() fclose(fid));

    headers = {};
    data    = {};
    row     = 0;

    while true
        line = fgetl(fid);
        if ~ischar(line)
            break;
        end
        if isempty(strtrim(line))
            continue;
        end

        fields = splitCsvLine(line);

        if isempty(headers)
            headers = fields;
            continue;
        end

        row = row + 1;
        for c = 1:numel(fields)
            data{row, c} = parseValue(fields{c});   %#ok<AGROW>
        end
        % Pad short rows so the result stays rectangular.
        for c = numel(fields)+1 : numel(headers)
            data{row, c} = NaN;   %#ok<AGROW>
        end
    end
end

function v = parseValue(s)
    s = strtrim(s);
    if isempty(s)
        v = NaN;
        return;
    end
    [num, ok] = str2num(s);   %#ok<ST2NM> - str2double misses Inf forms
    if ok && isscalar(num)
        v = num;
    else
        v = s;
    end
end

function fields = splitCsvLine(line)
    fields  = {};
    cur     = '';
    inQuote = false;
    i       = 1;

    while i <= numel(line)
        ch = line(i);
        if inQuote
            if ch == '"'
                if i < numel(line) && line(i+1) == '"'
                    cur(end+1) = '"';   %#ok<AGROW>
                    i = i + 1;
                else
                    inQuote = false;
                end
            else
                cur(end+1) = ch;        %#ok<AGROW>
            end
        else
            if ch == '"'
                inQuote = true;
            elseif ch == ','
                fields{end+1} = cur;    %#ok<AGROW>
                cur = '';
            else
                cur(end+1) = ch;        %#ok<AGROW>
            end
        end
        i = i + 1;
    end

    fields{end+1} = cur;
end
