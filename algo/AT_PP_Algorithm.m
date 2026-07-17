function res = AT_PP_Algorithm(nodes, tmap, S, D, P, vd, E0, beta, vwx, vwy)
G  = round(sqrt(size(nodes, 1)));
st = init_state(G);
sI = node2idx(S, G);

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

    if st.path_energy(uI) > E0, continue; end

    if isequal(u, D)
        path  = reconstruct_path(st.parent, S, D, G);
        eT    = turn_energy(path);
        dI    = node2idx(D, G);
        total = st.path_energy(dI) + eT;
        if total <= E0
            res.status       = 'Success';
            res.path         = path;
            res.path_energy  = st.path_energy;
            res.flight_dist  = st.flight_dist;
            res.ground_dist  = st.ground_dist;
            res.path_time    = st.path_time;
            res.turn_energy  = eT;
            res.total_energy = total;
            return;
        end
        continue;
    end

    nbs = get_neighbors(u, G, st.visited);
    for k = 1:size(nbs, 1)
        v  = nbs(k,:);
        vI = node2idx(v, G);
        [tij, dg_uv, df_uv] = calc_flight_stats(u, v, vd, vwx, vwy);
        if isinf(tij), continue; end
        new_energy = st.path_energy(uI) + P*tij;
        if new_energy > E0, continue; end
        new_flight = st.flight_dist(uI) + df_uv;
        new_hops   = st.path_hops(uI) + 1;
        new_acc_bw = st.acc_path_bw(uI) + tmap(vI);
        bw         = new_acc_bw / (new_hops + 1);
        [~,~,hv]   = calc_flight_stats(v, D, vd, vwx, vwy);
        new_cost   = new_flight + hv + beta/bw;
        if new_cost < st.path_cost(vI)
            if ~ismember(vI, frontier)
                frontier(end+1) = vI;
            end
            st.path_bw(vI)     = bw;
            st.acc_path_bw(vI) = new_acc_bw;
            st.parent(vI,:)    = u;
            st.ground_dist(vI) = st.ground_dist(uI) + dg_uv;
            st.flight_dist(vI) = new_flight;
            st.path_hops(vI)   = new_hops;
            st.path_time(vI)   = st.path_time(uI)  + tij;
            st.path_energy(vI) = new_energy;
            st.path_cost(vI)   = new_cost;
        end
    end
end
end