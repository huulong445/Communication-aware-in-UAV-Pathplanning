function [nodes, tmap] = cone_map_paper(G)
% CONE_MAP_PAPER  Ban do "cone" bam sat mo ta trong Sec. V-A cua paper:
%   "maximum throughput shows in the center, then linearly it decreases
%    to a minimum value, and finally it remains constant in the whole
%    border with a higher value than the minimum" (Fig. 4, trai).
%
%   Day chinh la kich ban "worst-case coverage" gay gian doan (discontinuity)
%   dung de test cac thuat toan greedy nhu paper de cap.
%
%   [nodes, tmap] = cone_map_paper(G)
%   nodes(idx,:) = [x y]  (toa do CHI SO LUOI, giong dinh dang cone_map/valley_map cu)
%   tmap(idx)             (throughput, Mbit/s)

% ------------------- CAC THAM SO CO THE CHINH -------------------
max_val    = 5.0;   % throughput toi da tai tam (Mbit/s) - theo thang mau Fig.4 (1-5)
min_val    = 1.0;   % throughput toi thieu, dat duoc o ranh gioi vung giam tuyen tinh
border_val = 2.0;   % throughput hang so o phan bien ngoai (phai > min_val)
R1_m       = 1500;  % ban kinh (met) ma tai do throughput giam tuyen tinh tu max_val -> min_val
% ngoai ban kinh nay, throughput nhay len border_val va giu hang so
% ------------------------------------------------------------------

R1_grid = m2gridlen(R1_m, G);

nodes = zeros(G*G, 2);
tmap  = zeros(G*G, 1);
center = (G + 1) / 2.0;

idx = 1;
for x = 1:G
    for y = 1:G
        nodes(idx,:) = [x y];
        d = hypot(x - center, y - center);
        if d <= R1_grid
            tmap(idx) = max_val - (max_val - min_val) * (d / R1_grid);
        else
            tmap(idx) = border_val;
        end
        idx = idx + 1;
    end
end
end