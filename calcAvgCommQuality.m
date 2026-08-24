function avgCommQuality = calcAvgCommQuality(dronePositions, r0, beta, v, R)
    % dronePositions: N x 2 matrix, each row is [x, y] for one drone
    n = size(dronePositions, 1);
    qualities = [];
    
    for i = 1:n
        for j = i+1:n   % avoid double-counting pairs
            r_ij = norm(dronePositions(i,:) - dronePositions(j,:));
            if r_ij <= R   % only count drones within communication range
                H = communicationQuality(r_ij, r0, beta, v);
                qualities(end+1) = H;
            end
        end
    end
    
    if isempty(qualities)
        avgCommQuality = 0;
    else
        avgCommQuality = mean(qualities);
    end
end