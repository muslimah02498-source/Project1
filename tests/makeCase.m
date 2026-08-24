function c = makeCase(name, fn)
%MAKECASE Build one test-case struct.
    c = struct('name', name, 'fn', fn);
end
