function res = MT_PP_Algorithm(nodes, tmap, S, D, P, vd, E0, beta, vwx, vwy)
% MT_PP_ALGORITHM  Minimum-Throughput Path Planning (Algorithm 2 trong paper).
%   Toi da hoa THONG LUONG THAP NHAT (worst-case bandwidth) doc tuyen duong,
%   thoa man ngan sach nang luong E0, bang tim kiem nhi phan (dichotomic
%   search) tren nguong thong luong b_level.
%
%   SUA LOI so voi ban truoc:
%   1) Bo sung LENH GOI KHONG DIEU KIEN PathMT_PP_Core() TRUOC vong lap
%      (dung ln.3 Algorithm 2 trong paper: "PATHMT-PP() // Compute the path").
%      Neu thieu buoc nay, khi b_step ban dau < b_res (thuong xay ra voi
%      cone map, vi S/D nam gan bien co throughput thap), vong while khong
%      chay lan nao va thuat toan tra ve 'Error' du thuc ra co the tim duoc
%      duong hop le.
%   2) b_step khoi tao = max(tmap)/2 dung theo mo ta Sec. V-C cua paper
%      ("bstep is set equal to half of the maximum achievable throughput
%       in the coverage map"), thay vi (b_max_local - b_min) nhu truoc.

G  = round(sqrt(size(nodes, 1)));
sI = node2idx(S, G);
dI = node2idx(D, G);

b_min       = min(tmap);                       % throughput thap nhat toan do thi
b_max_graph = max(tmap);                        % throughput cao nhat toan do thi
b_ceiling   = min(tmap(sI), tmap(dI));           % min{bS,bD}: tran ly thuyet cua b_level (ln.11)
b_res       = 0.1;                               % <-- CHO CHINH: do phan giai dung tim kiem

% ----- ln.3 (paper): goi PATHMT-PP() khong rang buoc lan dau tien -----
b_level = b_min;                                 % b_level = b_min -> khong prune node nao
best = PathMT_PP_Core(nodes, tmap, S, D, P, vd, b_level, beta, vwx, vwy);
if strcmp(best.status, 'Success')
    best.b_level = b_level;
end

% ----- ln.4-16 (paper): tim kiem nhi phan tren b_level -----
b_step = b_max_graph / 2.0;   % "bstep is set equal to half of max achievable throughput"

while b_step >= b_res
    feasible = strcmp(best.status, 'Success') && best.total_energy <= E0;

    if feasible && b_level < b_ceiling
        % path_energy <= E0 va con du dia tang QoS -> siet chat nguong (ln.11-14)
        b_step  = b_step / 2.0;
        b_level = b_level + b_step;
    elseif ~feasible
        % path_energy > E0 HOAC khong tim duoc duong -> noi long nguong (ln.5-10)
        b_step  = b_step / 2.0;
        b_level = b_level - b_step;
        if b_level < b_res
            b_level = b_min;
        end
    else
        break; % da hoi tu (feasible va da cham tran b_ceiling)
    end

    r = PathMT_PP_Core(nodes, tmap, S, D, P, vd, b_level, beta, vwx, vwy);

    if strcmp(r.status, 'Success')
        r.b_level = b_level;
        % Chi thay the "best" hien tai neu nghiem moi kha thi ve nang luong,
        % hoac "best" hien tai dang KHONG kha thi (can tiep tuc do gia tri tot hon)
        currently_feasible = strcmp(best.status, 'Success') && best.total_energy <= E0;
        if r.total_energy <= E0 || ~currently_feasible
            best = r;
        end
    end
end

res = best;
end


function res = PathMT_PP_Core(nodes, tmap, S, D, P, vd, b_level, beta, vwx, vwy)
% PATHMT_PP_CORE  Ham loi cua MT-PP (ln.17-55 Algorithm 2 trong paper),
%   GIU NGUYEN khong doi vi da bam sat pseudocode cua paper.

G  = round(sqrt(size(nodes,1)));
sI = node2idx(S, G);
dI = node2idx(D, G);
if tmap(sI) < b_level || tmap(dI) < b_level
    res.status = 'Error'; return;
end

st = init_state(G);
st.path_bw(sI)     = tmap(sI);
st.acc_path_bw(sI) = tmap(sI);
st.parent(sI,:)    = S;
st.ground_dist(sI) = 0;
st.flight_dist(sI) = 0;
st.path_hops(sI)   = 0;
st.path_time(sI)   = 0;
st.path_energy(sI) = 0;
[~,~,h0] = calc_flight_stats(S, D, vd, vwx, vwy);
st.path_cost(sI) = h0;

frontier = sI;
res.status = 'Error';

while ~isempty(frontier)
    [~, fi] = min(st.path_cost(frontier));
    uI = frontier(fi);
    frontier(fi) = [];
    st.visited(uI) = true;
    u = nodes(uI, :);

    if isequal(u, D)
        path = reconstruct_path(st.parent, S, D, G);
        eT   = turn_energy(path);
        res.status       = 'Success';
        res.path         = path;
        res.path_energy  = st.path_energy;
        res.flight_dist  = st.flight_dist;
        res.ground_dist  = st.ground_dist;
        res.path_time    = st.path_time;
        res.turn_energy  = eT;
        res.total_energy = st.path_energy(dI) + eT;
        return;
    end

    nbs = get_neighbors(u, G, st.visited);
    for k = 1:size(nbs, 1)
        v  = nbs(k,:);
        vI = node2idx(v, G);
        if tmap(vI) < b_level, continue; end

        [tij, dg_uv, df_uv] = calc_flight_stats(u, v, vd, vwx, vwy);
        if isinf(tij), continue; end

        new_flight = st.flight_dist(uI) + df_uv;
        if new_flight >= st.flight_dist(vI), continue; end

        bw = min(st.path_bw(uI), tmap(vI));
        [~,~,hv] = calc_flight_stats(v, D, vd, vwx, vwy);
        new_cost = new_flight + hv + beta/bw;

        if ~ismember(vI, frontier)
            frontier(end+1) = vI; %#ok<AGROW>
        end
        st.path_bw(vI)     = bw;
        st.parent(vI,:)    = u;
        st.ground_dist(vI) = st.ground_dist(uI) + dg_uv;
        st.flight_dist(vI) = new_flight;
        st.path_hops(vI)   = st.path_hops(uI) + 1;
        st.path_time(vI)   = st.path_time(uI)  + tij;
        st.path_energy(vI) = st.path_energy(uI) + P*tij;
        st.path_cost(vI)   = new_cost;
    end
end
end