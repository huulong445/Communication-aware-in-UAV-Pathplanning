%% UAV Communication-Aware Path Planning
% Main entry point
% Them tat ca subfolder vao path
addpath(genpath(fileparts(mfilename('fullpath'))));

%% Tham so chung
P      = 200.0;
vd     = 10.0;
E0     = 9000.0;
beta   = 1500.0;
vwx    = 2.0;
vwy    = 2.0;
GRID_SIZE = 30;   % co the tang len 101 de giong luoi trong paper

%% Demo 1 — Scenario A (cone map, symmetric)
fprintf('\n=== Scenario A: Cone map (symmetric) ===\n');
[nodes, tmap, S, D] = scenario_A(GRID_SIZE);
run_and_report(nodes, tmap, S, D, P, vd, E0, beta, vwx, vwy, GRID_SIZE, 'Scenario A - Cone map');

%% Demo 2 — Scenario B (cone map, asymmetric)
fprintf('\n=== Scenario B: Cone map (asymmetric) ===\n');
[nodes, tmap, S, D] = scenario_B(GRID_SIZE);
run_and_report(nodes, tmap, S, D, P, vd, E0, beta, vwx, vwy, GRID_SIZE, 'Scenario B - Cone map');

%% Demo 3 — Scenario C (cone map, theta = 135 do)
fprintf('\n=== Scenario C (theta=135 do): Cone map ===\n');
[nodes, tmap, S, D] = scenario_C(GRID_SIZE, 135);
run_and_report(nodes, tmap, S, D, P, vd, E0, beta, vwx, vwy, GRID_SIZE, 'Scenario C (theta=135) - Cone map');

%% Demo 4 — Scenario D (valley map)
fprintf('\n=== Scenario D: Valley map ===\n');
[nodes, tmap, S, D] = scenario_D(GRID_SIZE);
run_and_report(nodes, tmap, S, D, P, vd, E0, beta, vwx, vwy, GRID_SIZE, 'Scenario D - Valley map');


%% ------------------------------------------------------------------
function run_and_report(nodes, tmap, S, D, P, vd, E0, beta, vwx, vwy, GRID_SIZE, mapTitle)
% Ham dung chung: chay SP / AT-PP / MT-PP, in tom tat va ve ket qua,
% de tranh lap code cho 4 scenario.

    res_SP   = SP_Algorithm(nodes, tmap, S, D, P, vd, vwx, vwy);
    res_ATPP = AT_PP_Algorithm(nodes, tmap, S, D, P, vd, E0, beta, vwx, vwy);
    res_MTPP = MT_PP_Algorithm(nodes, tmap, S, D, P, vd, E0, beta, vwx, vwy);

    print_summary(res_SP,   'SP',    S, D, tmap, E0);
    print_summary(res_ATPP, 'AT-PP', S, D, tmap, E0);
    print_summary(res_MTPP, 'MT-PP', S, D, tmap, E0);

    % A*IPS chi lam tron duoc khi da co mot duong bay hop le (status = Success)
    plot_ATPP = res_ATPP;
    plot_MTPP = res_MTPP;
    
    if strcmp(res_ATPP.status, 'Success')
        res_ATPP_IPS = AStar_IPS(nodes, tmap, res_ATPP.path, P, vd, vwx, vwy);
        print_summary(res_ATPP_IPS, 'AT-PP+IPS', S, D, tmap, E0);
        plot_ATPP = res_ATPP_IPS; % ve duong DA lam tron len figure
    end
    if strcmp(res_MTPP.status, 'Success')
        res_MTPP_IPS = AStar_IPS(nodes, tmap, res_MTPP.path, P, vd, vwx, vwy);
        print_summary(res_MTPP_IPS, 'MT-PP+IPS', S, D, tmap, E0);
        plot_MTPP = res_MTPP_IPS; % ve duong DA lam tron len figure
    end
    

    % LUU Y (TAM THOI): dang truyen ban DA LAM TRON (plot_ATPP/plot_MTPP)
    % thay vi res_ATPP/res_MTPP goc, vi plot_results hien chi nhan toi da
    % 3 duong path. Gui minh plot_results.m de minh sua lai cho ve DUOC CA
    % 4-5 duong (SP, AT-PP, AT-PP+IPS, MT-PP, MT-PP+IPS) tren cung 1 figure
    % giong Fig. 2/7 trong paper, thay vi phai "thay the" nhu the nay.
    plot_results(GRID_SIZE, tmap, S, D, res_SP, plot_ATPP, plot_MTPP, mapTitle);
end