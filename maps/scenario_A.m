function [nodes, tmap, S, D] = scenario_A(G)
% SCENARIO_A  "A symmetric case on the cone map. The source is positioned
%   in (-1000,-1000) m and the destination in (1000,1000) m." (Fig. 5, trai)
%
%   [nodes, tmap, S, D] = scenario_A(G)
%   S, D tra ve o dang CHI SO LUOI [x y], dung truc tiep cho AT_PP_Algorithm,
%   MT_PP_Algorithm, SP_Algorithm giong nhu bien S, D trong main.m hien tai.

[nodes, tmap] = cone_map_paper(G);

S = [m2grid(-1000, G), m2grid(-1000, G)];
D = [m2grid( 1000, G), m2grid( 1000, G)];
end