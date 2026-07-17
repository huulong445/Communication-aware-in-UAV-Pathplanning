function res = PathMT_PP_Core(nodes, tmap, S, D, P, vd, b_level, beta, vwx, vwy)
G  = round(sqrt(size(nodes, 1)));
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
            frontier(end+1) = vI;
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