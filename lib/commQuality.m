function H = commQuality(r_ij, r0, beta, v)
%COMMQUALITY Link quality between two drones separated by distance R_IJ.
%
%   H = commQuality(r_ij, r0, beta, v)
%
%       H = r/sqrt(r^2 + r0^2) .* exp(-beta*(r/r0)^v)
%
%   The first factor is the near-field roll-off (H -> 0 as r -> 0, since
%   co-located drones share no useful link), the second is path loss.
%   R_IJ may be an array; R0, BETA and V are scalars.
%
%   This is the single definition of the channel model. It previously
%   existed twice: once in communicationQuality.m with beta=0.5, v=2, and
%   once inlined in the simulation with beta=3e-5, v=3 -- two different
%   models in one repository. The simulation's parameters are the ones
%   the results were produced with, so callers pass them explicitly.

    nearField = r_ij ./ sqrt(r_ij.^2 + r0^2);
    farField  = exp(-beta * (r_ij / r0).^v);
    H = nearField .* farField;
end
