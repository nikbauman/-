clear; clc;

N = 30;                           
radius = 150;      % Радиус связи для области 500x500

positions = [
 60  70;
100 120;
140  85;
200  60;
245 100;
275  80;
310 150;
 80 220;
130 260;
195 205;
220 230;
300 210;
370 180;
390  75;
395 140;
450  55;
470 120;
480 200;
375 305;
325 330;
290 290;
220 320;
150 335;
 90 310;
 60 400;
130 410;
200 420;
280 410;
360 388;
420 340
];

% --- Построение исходной матрицы связей и списка соседей ---
neighbors = cell(1,N);
adjMatrix_init = zeros(N);
for i = 1:N
    for j = 1:N
        if i ~= j
            dist = norm(positions(i,:) - positions(j,:));
            if dist < radius
                neighbors{i} = [neighbors{i}, j];
                adjMatrix_init(i,j) = 1;
            end
        end
    end
end

% --- Вычисление MPR для OLSR ---
MPR = cell(1,N);
for node = 1:N
    oneHop = unique(neighbors{node});
    twoHop = [];
    for nb = oneHop
        twoHop = [twoHop neighbors{nb}];
    end
    twoHop = unique(twoHop);
    twoHop(twoHop == node | ismember(twoHop, oneHop)) = [];
    mprSet = [];
    uncoveredTwoHop = twoHop;
    for t = twoHop
        covering = oneHop(cellfun(@(x) any(x==t), neighbors(oneHop)));
        if length(covering) == 1
            mprSet = [mprSet covering];
        end
    end
    mprSet = unique(mprSet);
    covered = [];
    for m = mprSet
        covered = [covered neighbors{m}];
    end
    covered = unique(covered);
    covered(covered == node | ismember(covered, oneHop)) = [];
    uncoveredTwoHop = setdiff(twoHop, covered);
    candidates = setdiff(oneHop, mprSet);
    while ~isempty(uncoveredTwoHop) && ~isempty(candidates)
        coverage = zeros(size(candidates));
        for idx = 1:length(candidates)
            coverage(idx) = length(intersect(neighbors{candidates(idx)}, uncoveredTwoHop));
        end
        [~, bestIdx] = max(coverage);
        best = candidates(bestIdx);
        mprSet = [mprSet best];
        covered = [covered neighbors{best}];
        covered = unique(covered);
        covered(covered == node | ismember(covered, oneHop)) = [];
        uncoveredTwoHop = setdiff(twoHop, covered);
        candidates = setdiff(candidates, best);
    end
    MPR{node} = unique(mprSet);
end
allMPRidx = unique([MPR{:}]);

graph_titles = { ...
    '1) Маршрут 1->15', ...
    '2) Маршрут 3->13', ...
    '3) Маршрут 1->15 (повтор)', ...
    '4) Разрыв второй связи в маршруте 1->15', ...
    '5) Новый маршрут 1->15 после разрыва', ...
    '6) Маршрут 5->25 (итоговое состояние)' ...
};
routeColors = {[1 0 0], [0 0.3 1], [1 0 0], [0.7 0 0], [1 0 0], [0.5 0 1]}; % По шагам

adjMatrix = adjMatrix_init; % Вводим изменяемую матрицу

%% 1) Маршрут 1->15
route_1_15_a = find_routeBFS(adjMatrix, 1, 15);
draw_graph(1, adjMatrix, positions, allMPRidx, route_1_15_a, [], graph_titles{1}, routeColors{1});

%% 2) Маршрут 3->13
route_3_13 = find_routeBFS(adjMatrix, 3, 13);
draw_graph(2, adjMatrix, positions, allMPRidx, route_3_13, [], graph_titles{2}, routeColors{2});

%% 3) Повтор маршрута 1->15 (топология не менялась)
route_1_15_b = find_routeBFS(adjMatrix, 1, 15);
draw_graph(3, adjMatrix, positions, allMPRidx, route_1_15_b, [], graph_titles{3}, routeColors{3});

%% 4) Рвём вторую связь в маршруте 1->15
if length(route_1_15_a) >= 2
    n1 = route_1_15_a(1);
    n2 = route_1_15_a(2);
    adjMatrix4 = adjMatrix;
    adjMatrix4(n1, n2) = 0;
    adjMatrix4(n2, n1) = 0;
    broken_edge = [n1 n2];
else
    adjMatrix4 = adjMatrix;
    broken_edge = [];
end
draw_graph(4, adjMatrix4, positions, allMPRidx, route_1_15_a, broken_edge, graph_titles{4}, routeColors{4});

%% 5) Новый маршрут 1->15
adjMatrix = adjMatrix4;
route_1_15_c = find_routeBFS(adjMatrix, 1, 15);
draw_graph(5, adjMatrix, positions, allMPRidx, route_1_15_c, [], graph_titles{5}, routeColors{5});

%% 6) Маршрут 5->25
route_5_25 = find_routeBFS(adjMatrix, 5, 25);
draw_graph(6, adjMatrix, positions, allMPRidx, route_5_25, [], graph_titles{6}, routeColors{6});

% === ПАРАМЕТРЫ сети/OLSR ===
pkt_hop_delay = 0.01;    % задержка 1 hop, сек
phop = 0.98;             % вероятность успеха на 1 hop
Tsim = 10;               % длительность симуляции, сек
T_Hello = 2;             % период HELLO, сек
T_TC = 5;                % период TC, сек

N = size(adjMatrix,1);   % общее число узлов в сети

% === Реалистичный расчет overhead ===
overhead_hello = floor(Tsim / T_Hello); % HELLO сообщений от 1 узла
overhead_tc = floor(Tsim / T_TC);       % TC сообщений от 1 узла
overhead_per_node = overhead_hello + overhead_tc;
total_overhead = N * overhead_per_node; % Всего служебных сообщений

results = struct('taskname',{},...
                 'rd_time',[],...
                 'delay',[],...
                 'pdr',[],...
                 'overhead',[],...
                 'hops',[]);

% (1) 1?15 (исход)
route = route_1_15_a;
hops = length(route)-1;
rd_time = pkt_hop_delay * hops;
delay = pkt_hop_delay * hops;
pdr = phop^hops;
results(end+1) = struct(...
    'taskname','1?15 (изнач)', ...
    'rd_time',rd_time, ...
    'delay',delay, ...
    'pdr',pdr, ...
    'overhead',total_overhead, ...
    'hops',hops);

% (2) 3?13
route = route_3_13;
hops = length(route)-1;
rd_time = pkt_hop_delay * hops;
delay = pkt_hop_delay * hops;
pdr = phop^hops;
results(end+1) = struct(...
    'taskname','3?13', ...
    'rd_time',rd_time, ...
    'delay',delay, ...
    'pdr',pdr, ...
    'overhead',total_overhead, ...
    'hops',hops);

% (3) 1?15 (после разрыва)
route = route_1_15_b;
hops = length(route)-1;
rd_time = pkt_hop_delay * hops;
delay = pkt_hop_delay * hops;
pdr = phop^hops;
results(end+1) = struct(...
    'taskname','1?15 (после разрыва)', ...
    'rd_time',rd_time, ...
    'delay',delay, ...
    'pdr',pdr, ...
    'overhead',total_overhead, ...
    'hops',hops);

% (4) 5?25
route = route_5_25;
hops = length(route)-1;
rd_time = pkt_hop_delay * hops;
delay = pkt_hop_delay * hops;
pdr = phop^hops;
results(end+1) = struct(...
    'taskname','5?25', ...
    'rd_time',rd_time, ...
    'delay',delay, ...
    'pdr',pdr, ...
    'overhead',total_overhead, ...
    'hops',hops);

% === AVERAGE ===
avg_rd      = mean([results.rd_time]);
avg_delay   = mean([results.delay]);
avg_pdr     = mean([results.pdr]);
avg_overhead= mean([results.overhead]);
avg_hops    = mean([results.hops]);

% === ВЫВОД НА ЭКРАН ===
fprintf('\n?? Метрики OLSR по всем маршрутам:\n');
fprintf('| %-22s | %8s | %8s | %6s | %20s | %5s |\n', ...
    'Маршрут', 'DiscTime', 'AvgDelay', 'PDR', 'Overhead (служ. сооб.)', 'Hops');
fprintf('|%s|\n', repmat('-',1,83));
for k=1:length(results)
    fprintf('| %-22s | %8.4f | %8.4f | %6.3f | %20d | %5d |\n', ...
        results(k).taskname, results(k).rd_time, results(k).delay, ...
        results(k).pdr, results(k).overhead, results(k).hops);
end
fprintf('| %-22s | %8.4f | %8.4f | %6.3f | %20d | %5d |\n', ...
    'СРЕДНЕЕ', avg_rd, avg_delay, avg_pdr, avg_overhead, avg_hops);%% --- Функция отрисовки графика ---

function draw_graph(figNum, adjMatrix, positions, allMPRidx, route, broken_edge, titletxt, routeColor)
    N = size(adjMatrix,1);
    figure(figNum); clf; hold on; axis equal; grid on;
    set(gcf,'Name', titletxt,'NumberTitle','off');
    title(titletxt, 'FontWeight','bold');
    xlabel('X'); ylabel('Y');
    axis([0 500 0 500]);

    % Связи между соседями
    for i = 1:N
        for j = find(adjMatrix(i,:))
            if i < j
                lstyle = '--';
                lwidth = 1.5;
                if ~isempty(broken_edge) && ...
                        ((i==broken_edge(1) && j==broken_edge(2)) || (i==broken_edge(2) && j==broken_edge(1)))
                    continue; % не рисуем рваную связь
                end
                plot([positions(i,1), positions(j,1)], [positions(i,2), positions(j,2)], lstyle, ...
                     'Color', [0.7 0.7 0.7], 'LineWidth', lwidth);
            end
        end
    end
    
    % Если нужно показать удалённую связь пунктиром
    if ~isempty(broken_edge)
        i = broken_edge(1); j = broken_edge(2);
        plot([positions(i,1), positions(j,1)], [positions(i,2), positions(j,2)], 'k:', 'LineWidth',3);
    end

    % Узлы: синие (обычные) и зелёные (MPR)
    for i = 1:N
        if ismember(i, allMPRidx)
            plot(positions(i,1), positions(i,2), 'o', 'MarkerSize', 14, ...
                'MarkerEdgeColor', 'k', 'MarkerFaceColor', [0 0.8 0],'LineWidth',2);
        else
            plot(positions(i,1), positions(i,2), 'o', 'MarkerSize', 12, ...
                'MarkerEdgeColor', 'r', 'MarkerFaceColor', 'b','LineWidth',2);
        end
        text(positions(i,1)+7, positions(i,2), num2str(i), ...
             'FontSize', 10, 'FontWeight', 'bold','Color','k');
    end

    % Маршрут
    if ~isempty(route)
        for idx = 1:length(route)-1
            p1 = positions(route(idx),:);
            p2 = positions(route(idx+1),:);
            plot([p1(1) p2(1)], [p1(2) p2(2)], '-', 'LineWidth',4, 'Color',routeColor);
        end
    end

    % Легенда
        h1 = plot(nan, nan, '--', 'Color', [0.7 0.7 0.7], 'LineWidth', 1.5); % связи
    h2 = plot(nan, nan, 'o', 'MarkerSize', 12, 'MarkerEdgeColor', 'r', ...
        'MarkerFaceColor', 'b','LineWidth',2); % обычные узлы
    h3 = plot(nan, nan, 'o', 'MarkerSize', 14, 'MarkerEdgeColor', 'k', ...
        'MarkerFaceColor', [0 0.8 0],'LineWidth',2); % MPR-узлы
    hR = plot(nan, nan, '-', 'LineWidth', 4, 'Color', routeColor); % маршрут

    legcell = {'Связи между соседями','Обычные узлы','MPR-узлы','Маршрут'};
    legplot = [h1 h2 h3 hR];

    % Если была разорвана связь - добавить в легенду
    if ~isempty(broken_edge)
        hB = plot(nan, nan, 'k:', 'LineWidth', 3);
        legplot = [legplot hB];
        legcell{end+1} = 'Разорванная связь';
    end

    legend(legplot, legcell, 'Location','northeastoutside');
    hold off;
end

%% --- BFS-поиск пути ---
function path = find_routeBFS(adj, startNode, endNode)
    N = size(adj,1);
    visited = false(1,N);
    prev = zeros(1,N);
    queue = startNode;
    visited(startNode) = true;

    while ~isempty(queue)
        current = queue(1);
        queue(1) = [];
        if current == endNode
            break;
        end
        neighbors = find(adj(current,:));
        for nb = neighbors
            if ~visited(nb)
                visited(nb) = true;
                prev(nb) = current;
                queue(end + 1) = nb;
            end
        end
    end

    % Восстановление маршрута:
    path = [];
    at = endNode;
    while at ~= 0
        path = [at path];
        at = prev(at);
    end
    if path(1) ~= startNode
        path = [];
    end
end