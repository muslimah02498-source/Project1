function assertTrue(cond, msg, varargin)
%ASSERTTRUE Assert COND is true, with a formatted message on failure.
    if ~all(cond(:))
        if nargin < 2
            msg = 'condition was false';
        end
        error('assertTrue:failed', msg, varargin{:});
    end
end
