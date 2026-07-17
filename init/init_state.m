function st = init_state(G)
N = G * G;
st.path_bw     = -ones(N, 1);
st.acc_path_bw = -ones(N, 1);
st.parent      = zeros(N, 2);
st.ground_dist = inf(N, 1);
st.flight_dist = inf(N, 1);
st.path_hops   = -ones(N, 1);
st.path_time   = -ones(N, 1);
st.path_energy = inf(N, 1);
st.path_cost   = inf(N, 1);
st.visited     = false(N, 1);
end