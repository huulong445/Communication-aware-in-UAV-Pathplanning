function idx = m2grid(coord_m, G, area_half_m)
% M2GRID  Chuyen mot toa do vat ly (met) sang chi so luoi gan nhat.
%
%   idx = m2grid(coord_m, G, area_half_m)
%
%   coord_m     : toa do theo met (vd -1000, 2000, ...)
%   G           : kich thuoc luoi (GRID_SIZE), luoi la G x G
%   area_half_m : nua be rong vung bay theo met (mac dinh 2000 -> vung 4km x 4km,
%                 giong Sec. V-A cua paper "4 km x 4 km area")
%
%   Anh xa tuyen tinh: [-area_half_m, +area_half_m] (met) -> [1, G] (chi so luoi)
%
%   *** CHO CHINH: doi area_half_m neu ban dung vung bay kich thuoc khac 4km x 4km ***

if nargin < 3
    area_half_m = 2000; % <-- CHO CHINH: nua canh vung bay (met)
end

scale = (G - 1) / (2 * area_half_m);
idx = round((coord_m + area_half_m) * scale) + 1;
idx = min(max(idx, 1), G); % kep trong [1, G]
end