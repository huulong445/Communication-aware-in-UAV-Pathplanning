function [nodes, tmap, S, D] = scenario_D(G)
% SCENARIO_D  "The source is positioned in (-1000,-1500) m and the
%   destination in (1000,1300) m, on the valleys map. Regarding the two low
%   throughput regions between the source and destination on the direct
%   path, this case enables us to demonstrate the deviation of the
%   resulting path from the low throughput regions." (Fig. 7)
%
%   [nodes, tmap, S, D] = scenario_D(G)

[nodes, tmap] = valley_map_paper(G);

S = [m2grid(-1000, G), m2grid(-1500, G)];
D = [m2grid( 1000, G), m2grid( 1300, G)];
end