function path = reconstruct_path(parent, S, D, G)
path = D;
cur  = D;
max_iter = G * G * 2;
for iter = 1:max_iter
    idx = node2idx(cur, G);
    p   = parent(idx, :);
    if isequal(p, [0 0])
        path = []; return;
    end
    if isequal(p, cur)
        break;
    end
    path = [p; path];
    cur  = p;
    if isequal(cur, S), break; end
end
end