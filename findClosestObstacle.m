function [closestCoordinates, closestDistance] = findClosestObstacle(targetCoordinates, swarm_obs)
%FINDCLOSESTOBSTACLE Nearest recorded obstacle point to a position.
%
%   coords              = findClosestObstacle(target, swarm_obs)
%   [coords, distance]  = findClosestObstacle(target, swarm_obs)
%
%   SWARM_OBS is an N-by-2 list of world-space obstacle points. Returns
%   the nearest one and its distance.
%
%   Two fixes over the original:
%
%   1. Empty input. The old version left closestIndex at 0 and then did
%      swarm_obs(0,:), which throws. Callers guarded this with
%      `if size(swarm_obs) > 0`, which is itself wrong (size with no
%      dimension returns [rows cols], and `if` requires all elements to be
%      true). Now an empty list returns [] and Inf, so callers can simply
%      test the distance.
%   2. The distance was recomputed by every caller on the very next line,
%      usually via pdist. It is returned directly now.

    if isempty(swarm_obs) || size(swarm_obs, 1) == 0
        closestCoordinates = [];
        closestDistance    = Inf;
        return;
    end

    % Vectorised: no loop over obstacles.
    deltas    = bsxfun(@minus, swarm_obs, targetCoordinates(:)');
    distances = sqrt(sum(deltas.^2, 2));

    [closestDistance, closestIndex] = min(distances);
    closestCoordinates = swarm_obs(closestIndex, :);
end
