function assertClose(actual, expected, tol, label)
%ASSERTCLOSE Assert two numeric arrays agree within TOL.
    if nargin < 3 || isempty(tol),   tol = 1e-9;      end
    if nargin < 4 || isempty(label), label = 'value'; end

    if ~isequal(size(actual), size(expected))
        error('assertClose:size', '%s: size %s, expected %s', ...
              label, mat2str(size(actual)), mat2str(size(expected)));
    end

    d = abs(actual(:) - expected(:));
    bad = d > tol & ~(isnan(actual(:)) & isnan(expected(:)));

    if any(bad)
        i = find(bad, 1);
        error('assertClose:value', '%s: got %.12g, expected %.12g (diff %.3g)', ...
              label, actual(i), expected(i), d(i));
    end
end
