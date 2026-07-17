function [nodes, tmap, S, D] = scenario_B(G)
% SCENARIO_B  "An asymmetric case on the cone map. The source is positioned
%   in (-1000,-1000) m and the destination in (2000,2000) m." (Fig. 5, trai)
%
%   [nodes, tmap, S, D] = scenario_B(G)

[nodes, tmap] = cone_map_paper(G);

S = [m2grid(-1000, G), m2grid(-1000, G)];
D = [m2grid( 2000, G), m2grid( 2000, G)];
end