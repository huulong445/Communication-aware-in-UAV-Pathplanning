function print_summary(res, name, S, D, tmap, E0)
G = round(sqrt(length(tmap)));
if ~strcmp(res.status, 'Success')
    fprintf('%-8s | Error\n', name);
    return;
end
path   = res.path;
bw_arr = arrayfun(@(k) tmap(node2idx(path(k,:), G)), 1:size(path,1));
dI     = node2idx(D, G);
energy = res.total_energy;
status = 'OK';
if energy > E0, status = 'E>budget'; end
fprintf('%-8s | %-8s | dist=%7.2f | energy=%9.2f | avgBW=%6.2f | minBW=%6.2f | hops=%d\n', ...
    name, status, ...
    res.ground_dist(dI), energy, ...
    mean(bw_arr), min(bw_arr), ...
    size(path,1)-1);
end