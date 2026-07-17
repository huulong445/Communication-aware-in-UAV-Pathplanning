function plot_results(G, tmap, S, D, res_SP, res_ATPP, res_MTPP, title_str)
grid_img = zeros(G, G);
for x = 1:G
    for y = 1:G
        grid_img(y,x) = tmap(node2idx([x y], G));
    end
end

figure('Name', title_str);
imagesc(grid_img);
colorbar;
colormap(gca, 'parula');
hold on;

algo_list  = {res_SP,   res_ATPP, res_MTPP};
algo_names = {'SP',     'MT-PP',  'AT-PP'};
colors     = {'r',      'w',      'g'};
styles     = {'-',     '-',      '-'};

for k = 1:3
    r = algo_list{k};
    if strcmp(r.status, 'Success')
        px = r.path(:,1);
        py = r.path(:,2);
        plot(px, py, [colors{k} styles{k}], ...
            'LineWidth', 2.5, ...
            'DisplayName', algo_names{k});
    end
end

plot(S(1), S(2), 'ko', 'MarkerSize', 10, ...
    'MarkerFaceColor', 'k', 'DisplayName', 'Start');
plot(D(1), D(2), 'ks', 'MarkerSize', 10, ...
    'MarkerFaceColor', 'k', 'DisplayName', 'Goal');

legend('Location', 'southeast');
title(title_str);
xlabel('X'); ylabel('Y');
set(gca, 'YDir', 'normal');
grid on;
hold off;
end