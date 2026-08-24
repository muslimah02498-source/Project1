function H = communicationQuality(r_ij, r0, beta, v)
    % H(r_ij) = communication quality between two drones at distance r_ij
    % Inputs:
    %   r_ij  - distance between the two drones
    %   r0    - reference distance (near-field effect parameter)
    %   beta  - path-loss scaling constant
    %   v     - path-loss exponent (typically between 2 and 4)
    
    nearField = r_ij ./ sqrt(r_ij.^2 + r0^2);
    farField  = exp(-beta * (r_ij / r0).^v);
    
    H = nearField .* farField;
end