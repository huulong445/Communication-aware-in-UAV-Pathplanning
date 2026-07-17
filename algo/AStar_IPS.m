function res = AStar_IPS(nodes, tmap, path_in, P, vd, vwx, vwy, b_min)
% ASTAR_IPS  Improved Post-Smoothing (A*IPS), Sec. IV-B.2 trong paper.
%
%   Lam tron (rut ngan) mot duong bay DA TIM DUOC boi AT-PP hoac MT-PP
%   (bi rang buoc theo canh luoi 8 huong). Khac voi A*PS co dien, tai moi
%   buoc quet, A*IPS DONG THOI kiem tra Line-Of-Sight (LOS) song song tu
%   nut ke tiep dang xet toi DICH CUOI D. Neu tim thay LOS truc tiep toi D,
%   thuat toan DUNG NGAY (khong phai "bat dau lai" tu dau nhu A*PS khi mat
%   LOS), giup A*IPS cho duong ngan hon hoac bang A*PS voi thoi gian tinh
%   toan it hon (Table 4 trong paper).
%
%   INPUT:
%     nodes, tmap : giong dinh dang dung trong AT_PP_Algorithm/MT_PP_Algorithm
%     path_in     : duong bay CHUA lam tron, Nx2 [x y] (vd: res.path tra ve
%                   tu AT_PP_Algorithm hoac MT_PP_Algorithm)
%     P, vd, vwx, vwy : giong tham so cua AT-PP/MT-PP
%     b_min       : nguong throughput toi thieu de coi mot nut la "vung
%                   thap" khi xet LOS (mac dinh = median(tmap))
%                   <-- CHO CHINH neu muon LOS "khat khe" hon/long hon
%
%   OUTPUT: res CUNG CAU TRUC voi AT_PP_Algorithm/MT_PP_Algorithm:
%     res.status, res.path, res.path_energy, res.flight_dist,
%     res.ground_dist, res.path_time, res.turn_energy, res.total_energy
%     (path_energy/flight_dist/ground_dist/path_time la mang G*G x 1,
%      Inf o cac nut KHONG nam tren duong da lam tron, giong quy uoc cua
%      AT_PP_Algorithm/MT_PP_Algorithm)

G = round(sqrt(size(nodes,1)));

if nargin < 8 || isempty(b_min)
    b_min = median(tmap); % <-- CHO CHINH: nguong "vung throughput thap" mac dinh
end

if size(path_in,1) < 2
    res.status = 'Error';
    return;
end

S = path_in(1,:);
D = path_in(end,:);
N = size(path_in,1);

% ------------------- Buoc 1: chay A*IPS de rut gon danh sach nut -------------------
smoothed = S;
i = 1; % chi so cua nut hien tai trong path_in

while ~isequal(smoothed(end,:), D)
    current = path_in(i,:);
    best_j  = i + 1;
    reached_D_shortcut = false;

    j = i + 1;
    while j + 1 <= N
        candidate = path_in(j+1,:);

        % --- Diem cai tien cua A*IPS (khong co o A*PS): do LOS SONG SONG toi D ---
        if has_LOS(path_in(j,:), D, nodes, tmap, b_min, G)
            best_j = j;
            reached_D_shortcut = true;
            break;
        end

        % --- Dieu kien cua A*PS goc: mo rong tam nhin cua current cang xa cang tot ---
        if has_LOS(current, candidate, nodes, tmap, b_min, G)
            best_j = j + 1;
            j = j + 1;
        else
            break;
        end
    end

    smoothed(end+1,:) = path_in(best_j,:); %#ok<AGROW>
    i = best_j;

    if reached_D_shortcut
        break;
    end
end

if ~isequal(smoothed(end,:), D)
    smoothed(end+1,:) = D; %#ok<AGROW>
end

% ------------------- Buoc 2: tinh lai cac chi so hanh trinh doc theo duong da lam tron -------------------
flight_dist_arr = inf(G*G,1);
ground_dist_arr = inf(G*G,1);
path_time_arr   = inf(G*G,1);
path_energy_arr = inf(G*G,1);

s0 = node2idx(smoothed(1,:), G);
flight_dist_arr(s0) = 0;
ground_dist_arr(s0) = 0;
path_time_arr(s0)   = 0;
path_energy_arr(s0) = 0;

for k = 1:size(smoothed,1)-1
    u = smoothed(k,:);
    v = smoothed(k+1,:);
    uI = node2idx(u, G);
    vI = node2idx(v, G);

    [tij, dg_uv, df_uv] = calc_flight_stats(u, v, vd, vwx, vwy);

    flight_dist_arr(vI) = flight_dist_arr(uI) + df_uv;
    ground_dist_arr(vI) = ground_dist_arr(uI) + dg_uv;
    path_time_arr(vI)   = path_time_arr(uI)   + tij;
    path_energy_arr(vI) = path_energy_arr(uI) + P * tij;
end

dI = node2idx(D, G);
eT = turn_energy(smoothed);

res.status       = 'Success';
res.path         = smoothed;
res.flight_dist  = flight_dist_arr;
res.ground_dist  = ground_dist_arr;
res.path_time    = path_time_arr;
res.path_energy  = path_energy_arr;
res.turn_energy  = eT;
res.total_energy = path_energy_arr(dI) + eT;
end


% ================================================================
function ok = has_LOS(u, u2, nodes, tmap, b_min, G) %#ok<INUSL>
% HAS_LOS  Kiem tra Line-Of-Sight giua 2 nut (Sec. IV-B.1): dung Bresenham
%   de lay danh sach nut tren doan thang u-u2; LOS bi chan neu doan thang
%   di xuyen qua BAT KY nut nao co throughput < b_min.
%
%   GHI CHU: day la mot dien giai DON GIAN HOA cua dieu kien LOS trong
%   paper (paper con mo ta them dieu kien "di GIUA hai nut thap chia se
%   1 canh", dua tren thuat toan Grid o tai lieu tham khao [45] khong duoc
%   trinh bay chi tiet). Neu can khat khe hon, co the mo rong ham nay.

    pts = bresenham_line(u, u2);
    for k = 1:size(pts,1)
        idx_k = node2idx(pts(k,:), G);
        if tmap(idx_k) < b_min
            ok = false;
            return;
        end
    end
    ok = true;
end


% ================================================================
function pts = bresenham_line(p0, p1)
% BRESENHAM_LINE  Thuat toan ve duong thang Bresenham [44], dung trong
%   paper de kiem tra LOS giua 2 nut tren luoi (Sec. IV-B.1).

    x0 = p0(1); y0 = p0(2);
    x1 = p1(1); y1 = p1(2);

    dx = abs(x1 - x0); sx = sign(x1 - x0);
    dy = -abs(y1 - y0); sy = sign(y1 - y0);
    err = dx + dy;

    pts = [x0 y0];
    x = x0; y = y0;
    while ~(x == x1 && y == y1)
        e2 = 2*err;
        if e2 >= dy
            err = err + dy;
            x = x + sx;
        end
        if e2 <= dx
            err = err + dx;
            y = y + sy;
        end
        pts(end+1,:) = [x y]; %#ok<AGROW>
    end
end