function [nodes, tmap, S, D] = scenario_C(G, theta_deg)
% SCENARIO_C  "We positioned the source and the destination at theta degrees
%   from the peak of throughput on the cone map. It allows us to investigate
%   how a path is deviated from its direction through the high throughput
%   region." (Fig. 5, phai). Paper test theta = 45, 90, 135, 180 do (Fig. 6/8).
%
%   [nodes, tmap, S, D] = scenario_C(G, theta_deg)
%   theta_deg : goc theta (do). Mac dinh = 135 (kich ban duoc dung o Fig. 8,
%               Table 2, Table 3, Table 4, Table 5 trong paper).
%
%   Quy uoc goc: S va D nam tren mot duong tron ban kinh r_m quanh tam (dinh
%   throughput), lech nhau dung theta do. Khi theta = 180 do, ket qua trung
%   voi Scenario A (S=(-1000,-1000)m, D=(1000,1000)m) - dung de kiem tra
%   tinh nhat quan giua cac scenario.

if nargin < 2
    theta_deg = 135; % <-- CHO CHINH: doi sang 45/90/180 de tai tao Fig.6/8
end

% ------------------- CAC THAM SO CO THE CHINH -------------------
r_m       = 1000 * sqrt(2);  % ban kinh (met) tu tam den S va D (~1414.21 m,
% bang khoang cach trong Scenario A/B de nhat quan)
S_angle_deg = 225;            % goc co dinh cua S (do), giong huong (-1000,-1000)
% ------------------------------------------------------------------

D_angle_deg = S_angle_deg - theta_deg;

Sx_m = r_m * cosd(S_angle_deg);
Sy_m = r_m * sind(S_angle_deg);
Dx_m = r_m * cosd(D_angle_deg);
Dy_m = r_m * sind(D_angle_deg);

[nodes, tmap] = cone_map_paper(G);

S = [m2grid(Sx_m, G), m2grid(Sy_m, G)];
D = [m2grid(Dx_m, G), m2grid(Dy_m, G)];
end