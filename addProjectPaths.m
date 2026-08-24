function addProjectPaths()
%ADDPROJECTPATHS Put this project's lib/ directory on the search path.
%
%   Call once at the top of any entry-point script. Safe to call repeatedly.
%
%   The path is resolved relative to this file rather than to pwd, so the
%   project works when called from another directory.

    here = fileparts(mfilename('fullpath'));
    libDir = fullfile(here, 'lib');

    if exist(libDir, 'dir') && isempty(strfind([path, pathsep], [libDir, pathsep]))
        addpath(libDir);
    end
end
