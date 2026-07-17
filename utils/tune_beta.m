function tune_beta(nodes, tmap, S, D, P, vd, E0, vwx, vwy, beta_values)
% TUNE_BETA  Do gia tri beta phu hop cho AT-PP TREN CHINH LUOI/COORDINATE
%   dang dung (Sec. V-C va Fig. 6 trong paper).
%
%   Ly do can lam viec nay: paper tune beta=1500 cho he toa do TINH BANG
%   MET (~0-4000). Neu ban dung luoi CHI SO (grid-index, ~1-30 hoac 1-101)
%   thi thang do khoang cach hoan toan khac -> beta=1500 se qua lon, lam
%   so hang beta/bw lan at hoan toan so hang khoang cach trong ham chi phi,
%   khien AT-PP tham lam mot cach kem hieu qua (path dai nhung avgBW van
%   te hon SP). Ham nay quet nhieu gia tri beta va ve bieu do avgBW / do
%   dai duong bay theo beta, giong Fig. 6, de ban tu chon beta hop ly.
%
%   Cach dung:
%     [nodes, tmap, S, D] = scenario_A(30);
%     tune_beta(nodes, tmap, S, D, 200, 10, 9000, 0, 0);
%
%   beta_values (tuy chon): danh sach cac gia tri beta muon quet thu.
%     Neu khong truyen vao, ham tu tao mot dai log-scale hop ly dua tren
%     thang do khoang cach thuc te cua luoi hien tai.

G = round(sqrt(size(nodes,1)));

if nargin < 10 || isempty(beta_values)
    % <-- CHO CHINH: neu muon quet dai gia tri khac, sua truc tiep o day
    % hoac truyen beta_values khi goi ham.
    max_grid_dist = (G - 1) * sqrt(2);  % duong cheo toi da cua luoi
    beta_values = max_grid_dist * [0.05 0.1 0.2 0.5 1 2 5 10 20 50];
end

n = numel(beta_values);
avg_bw    = nan(1, n);
min_bw    = nan(1, n);
dist_vals = nan(1, n);
status_ok = false(1, n);

dI = node2idx(D, G);

for i = 1:n
    r = AT_PP_Algorithm(nodes, tmap, S, D, P, vd, E0, beta_values(i), vwx, vwy);
    if strcmp(r.status, 'Success')
        status_ok(i) = true;
        path = r.path;
        bw_along = zeros(size(path,1), 1);
        for k = 1:size(path,1)
            bw_along(k) = tmap(node2idx(path(k,:), G));
        end
        avg_bw(i)    = mean(bw_along);
        min_bw(i)    = min(bw_along);
        dist_vals(i) = r.flight_dist(dI);
    end
end

% ------------------- In bang ket qua -------------------
fprintf('\n%-12s %-10s %-10s %-10s %-10s\n', 'beta', 'status', 'avgBW', 'minBW', 'dist');
for i = 1:n
    if status_ok(i)
        fprintf('%-12.4g %-10s %-10.3f %-10.3f %-10.3f\n', ...
            beta_values(i), 'OK', avg_bw(i), min_bw(i), dist_vals(i));
    else
        fprintf('%-12.4g %-10s\n', beta_values(i), 'Error');
    end
end

% ------------------- Ve bieu do (giong Fig. 6 trong paper) -------------------
figure('Name', 'Beta tuning (AT-PP)');
yyaxis left
plot(beta_values, avg_bw, '-o', 'LineWidth', 2);
ylabel('Average throughput doc duong (Mbit/s)');

yyaxis right
plot(beta_values, dist_vals, '-s', 'LineWidth', 2);
ylabel('Do dai duong bay (don vi luoi)');

set(gca, 'XScale', 'log');
xlabel('\beta');
title('Do beta cho AT-PP (giong phuong phap Fig. 6 trong paper)');
legend('Avg throughput', 'Flight distance', 'Location', 'best');
grid on;
end