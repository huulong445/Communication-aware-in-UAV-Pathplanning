function nb = get_neighbors(u, G, visited)
nb = [];
for dx = -1:1
    for dy = -1:1
        if dx == 0 && dy == 0, continue; end
        v = u + [dx dy];
        if v(1) < 1 || v(1) > G || v(2) < 1 || v(2) > G
            continue;
        end
        if visited(node2idx(v, G)), continue; end
        nb = [nb; v];
    end
end
end