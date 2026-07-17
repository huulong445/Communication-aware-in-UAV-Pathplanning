function d_grid = m2gridlen(len_m, G, area_half_m)
% M2GRIDLEN  Chuyen mot khoang cach vat ly (met) sang khoang cach tuong duong
%            trong don vi chi so luoi (dung de dinh nghia ban kinh, sigma, ... 
%            cho cac ham tao ban do throughput theo dung ty le voi m2grid.m).
%
%   d_grid = m2gridlen(len_m, G, area_half_m)

if nargin < 3
    area_half_m = 2000; % <-- CHO CHINH: phai giong voi gia tri dung trong m2grid.m
end

scale = (G - 1) / (2 * area_half_m);
d_grid = len_m * scale;
end