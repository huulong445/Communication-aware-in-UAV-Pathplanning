function [nodes, tmap] = valley_map_paper(G)
% VALLEY_MAP_PAPER  Ban do "valleys" bam sat mo ta trong Sec. V-A cua paper:
%   "the coverage is continuous with four low throughput valleys" (Fig. 4, phai).
%
%   Nen (base) lien tuc, tru di 4 "ho" throughput thap dat doi xung quanh tam,
%   giong bo cuc 4 diem xanh dam trong Fig. 4 (phai).
%
%   [nodes, tmap] = valley_map_paper(G)

% ------------------- CAC THAM SO CO THE CHINH -------------------
base_val      = 3.5;   % throughput nen (Mbit/s) - theo thang mau Fig.4 (~1-3.5)
dip_depth     = 2.5;   % do sau moi "ho" throughput (Mbit/s)
min_val       = 1.0;   % gia tri throughput toi thieu (clip san)
sigma_m       = 500;   % do rong (met) cua moi ho (dan Gauss)
valley_offset_m = 1000; % khoang cach (met) tu tam den tam 4 ho, doi xung 4 goc phan tu
% ------------------------------------------------------------------

sigma_grid  = m2gridlen(sigma_m, G);
offset_grid = m2gridlen(valley_offset_m, G);
center = (G + 1) / 2.0;

% Tam 4 ho, doi xung quanh center, tuong tu bo cuc trong Fig.4 (phai)
valley_centers = center + [ offset_grid,  offset_grid;
    offset_grid, -offset_grid;
    -offset_grid,  offset_grid;
    -offset_grid, -offset_grid];

nodes = zeros(G*G, 2);
tmap  = zeros(G*G, 1);

idx = 1;
for x = 1:G
    for y = 1:G
        nodes(idx,:) = [x y];
        val = base_val;
        for k = 1:size(valley_centers,1)
            dx = x - valley_centers(k,1);
            dy = y - valley_centers(k,2);
            val = val - dip_depth * exp(-(dx^2 + dy^2) / (2 * sigma_grid^2));
        end
        tmap(idx) = max(min_val, val);
        idx = idx + 1;
    end
end
end