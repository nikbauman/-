clear; clc; close all;

%% ?? === Параметры ===
numNodes = 30;
areaSize = 500;
commRadius = 120; % Радиус связи подбирай по ситуации

startNode = 1;
endNode = 15;
ACTIVE_ROUTE_TIMEOUT = 40; % минут

%% ? === Фиксированные координаты узлов ===
coords = [
    60 70;
    100 120;
    140 85;
    200 60;
    245 100;
    275 80;
    310 150;
    80 220;
    130 260;
    195 205;
    220 230;
    300 210;
    370 180;
    390 75;
    395 140;
    450 55;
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

%% ?? === Генерация соседей ===
neighbors = cell(numNodes,1);
for i = 1:numNodes
    dist = sqrt(sum((coords - coords(i,:)).^2, 2));
    neighbors{i} = find(dist <= commRadius & dist > 0)';
end

%% ? === AODV: BFS ===
visited = false(numNodes,1);
parent  = zeros(numNodes,1);
hopCount = Inf(numNodes,1);

rreq_bcast_id = randi([1 1e3]);
src_seq_num = randi([1 1e5]);
dst_seq_num = randi([1 1e5]);

disp(' ')
disp('================================')
disp('|            RREQ              |')
disp('================================')
fprintf('| Тип | Флаг | Хоп | Bcast_ID |\n')
fprintf('|  1  |  0   |  0  |   %4d   |\n', rreq_bcast_id)
disp('--------------------------------')
fprintf('| Получатель: %2d | DestSeq: %6d |\n', endNode, dst_seq_num)
fprintf('| Источник : %2d  | SrcSeq : %6d |\n', startNode, src_seq_num)
disp('================================')
disp(' ')

queue = startNode;
visited(startNode) = true;
hopCount(startNode) = 0;
pathFound = false;

while ~isempty(queue)
    curr = queue(1);
    queue(1) = [];
    if curr == endNode
        pathFound = true;
        break;
    end
    for n = neighbors{curr}
        if ~visited(n)
            visited(n) = true;
            parent(n) = curr;
            hopCount(n) = hopCount(curr) + 1;
            queue(end+1) = n;
        end
    end
end

%% ? === Восстановление пути ===
if pathFound
    path = endNode;
    while path(1) ~= startNode
        path = [parent(path(1)), path];
    end
else
    disp('Путь не найден!');
    path = [];
end

%% ? === Маршрутные таблицы ===
for i = 1:numNodes
    routeTable{i} = struct('dest', {}, 'nextHop', {}, 'hopCount', {}, ...
        'destSeq', {}, 'lifetime', {}, 'active', {});
end

if pathFound
    lifetime = ACTIVE_ROUTE_TIMEOUT; % время жизни маршрута
    rrep_bcast_id = rreq_bcast_id;
    disp(' ')
    disp('================================')
    disp('|            RREP              |')
    disp('================================')
    fprintf('| Тип | Флаг | Хоп | Bcast_ID | Lifetime |\n')
    fprintf('|  2  |  0   | %2d  |  %4d   |  %5d  |\n', numel(path)-1, rrep_bcast_id, lifetime)
    disp('--------------------------------')
    fprintf('| Получатель: %2d | DestSeq: %6d |\n', endNode, dst_seq_num)
    fprintf('| Источник : %2d  | SrcSeq : %6d |\n', startNode, src_seq_num)
    disp('================================')
    disp(' ')
    
    % RREP: обратный путь от назначения к источнику
    for k = numel(path):-1:2
        prev = path(k-1);
        curr = path(k);
        entry_idx = numel(routeTable{prev})+1;
        routeTable{prev}(entry_idx).dest     = endNode;
        routeTable{prev}(entry_idx).nextHop  = curr;
        routeTable{prev}(entry_idx).hopCount = numel(path)-k+1;
        routeTable{prev}(entry_idx).destSeq  = dst_seq_num;
        routeTable{prev}(entry_idx).lifetime = lifetime;
        routeTable{prev}(entry_idx).active   = true;
    end
end

%% ? === Вывод таблиц маршрутов ===
disp('================= ТАБЛИЦЫ МАРШРУТОВ =================')
for iNode = 1:numNodes
    fprintf('--- Узел %2d ---\n', iNode);
    if isempty(routeTable{iNode})
        disp('Маршрутов нет.');
        continue;
    end
    fprintf('%6s %8s %8s %10s %10s %8s\n', 'dest','nextHop','hopCount','destSeq','lifetime','active');
    for k = 1:numel(routeTable{iNode})
        r = routeTable{iNode}(k);
        fprintf('%6d %8d %8d %10d %10d %8d\n', r.dest, r.nextHop, r.hopCount, r.destSeq, r.lifetime, r.active);
    end
end

%% ? === Демонстрация передачи пакета ===
if pathFound
    disp(' ')
    disp('Отправка пакета по найденному маршруту:')
    node = startNode;
    hops = 0;
    while node ~= endNode
        routeEntries = [routeTable{node}.dest];
        match = find(routeEntries == endNode & [routeTable{node}.active],1);
        if isempty(match)
            disp('!!! Маршрут потерян по пути !!!');
            break;
        end
        next = routeTable{node}(match).nextHop;
        fprintf('%d ? %d\n', node, next);
        % === Продлеваем время жизни! ===
        routeTable{node}(match).lifetime = ACTIVE_ROUTE_TIMEOUT;
        
        node = next;
        hops = hops + 1;
        if hops > numNodes
            disp('!!! Зацикливание маршрута !!!');
            break
        end
    end
    if node == endNode
        fprintf('Доставлено %d\n', endNode);
    end
end

%% ? === Симуляция старения маршрутов ===
disp(' ')
disp('--- Имитируем прохождение времени и удаление маршрутов ---')
timeStep = 20;    % минут
numSteps = 6;

for t = 1:numSteps
    disp(['Время: ',num2str(t*timeStep),' минут прошло...'])
    for iNode = 1:numNodes
        for k = 1:numel(routeTable{iNode})
            if routeTable{iNode}(k).active
                routeTable{iNode}(k).lifetime = routeTable{iNode}(k).lifetime - timeStep;
                if routeTable{iNode}(k).lifetime <= 0
                    routeTable{iNode}(k).active = false;
                end
            end
        end
    end
    % Показываем таблицу любого из узлов (пример - startNode)
    disp(['Таблица маршрутов узла ',num2str(startNode),':'])
    fprintf('%6s %8s %8s %10s %10s %8s\n', 'dest','nextHop','hopCount','destSeq','lifetime','active');
    for k = 1:numel(routeTable{startNode})
        r = routeTable{startNode}(k);
        fprintf('%6d %8d %8d %10d %10d %8d\n', r.dest, r.nextHop, r.hopCount, r.destSeq, r.lifetime, r.active);
    end
    disp(' ')
end

%% ? === Новый поиск маршрута (реинициализация) ===
disp(' ')
disp('ПУСКАЕМ новый RREQ c тем же source/dest для обновления маршрута!')
parent  = zeros(numNodes,1);
visited = false(numNodes,1);
hopCount = Inf(numNodes,1);
queue = startNode;
visited(startNode) = true;
hopCount(startNode) = 0;
pathFound2 = false;
while ~isempty(queue)
    curr = queue(1);
    queue(1) = [];
    if curr == endNode
        pathFound2 = true;
        break;
    end
    for n = neighbors{curr}
        if ~visited(n)
            visited(n) = true;
            parent(n) = curr;
            hopCount(n) = hopCount(curr) + 1;
            queue(end+1) = n;
        end
    end
end
if pathFound2
    path2 = endNode;
    while path2(1) ~= startNode
        path2 = [parent(path2(1)), path2];
    end
    lifetime2 = ACTIVE_ROUTE_TIMEOUT;
    dst_seq_num2 = dst_seq_num + 1; % Типа увеличился seq номер
    
    % Обновляем маршруты по новому пути
    for k = numel(path2):-1:2
        prev = path2(k-1);
        curr = path2(k);
        match = [];
        % Если уже существует маршрут к endNode, перезапишем
        for j = 1:numel(routeTable{prev})
            if routeTable{prev}(j).dest == endNode
                match = j;
                break;
            end
        end
        if isempty(match)
            entry_idx = numel(routeTable{prev})+1;
        else
            entry_idx = match;
        end
        routeTable{prev}(entry_idx).dest     = endNode;
        routeTable{prev}(entry_idx).nextHop  = curr;
        routeTable{prev}(entry_idx).hopCount = numel(path2)-k+1;
        routeTable{prev}(entry_idx).destSeq  = dst_seq_num2;
        routeTable{prev}(entry_idx).lifetime = lifetime2;
        routeTable{prev}(entry_idx).active   = true;
    end
    
    % ? Печать обновлённых таблиц маршрутов
    disp('================= ОБНОВЛЁННЫЕ ТАБЛИЦЫ МАРШРУТОВ =================')
    for iNode = 1:numNodes
        fprintf('--- Узел %2d ---\n', iNode);
        if isempty(routeTable{iNode})
            disp('Маршрутов нет.');
            continue;
        end
        fprintf('%6s %8s %8s %10s %10s %8s\n', 'dest','nextHop','hopCount','destSeq','lifetime','active');
        for k = 1:numel(routeTable{iNode})
            r = routeTable{iNode}(k);
            fprintf('%6d %8d %8d %10d %10d %8d\n', r.dest, r.nextHop, r.hopCount, r.destSeq, r.lifetime, r.active);
        end
    end
    
    % ? Демонстрация передачи пакета по новому маршруту
    disp(' ')
    disp('Передача пакета по обновлённому маршруту:')
    node = startNode;
    hops = 0;
    while node ~= endNode
        routeEntries = [routeTable{node}.dest];
        match = find(routeEntries == endNode & [routeTable{node}.active],1);
        if isempty(match)
            disp('!!! Маршрут потерян по пути !!!');
            break;
        end
        next = routeTable{node}(match).nextHop;
        fprintf('%d -> %d\n', node, next);
        routeTable{node}(match).lifetime = ACTIVE_ROUTE_TIMEOUT;
        node = next;
        hops = hops + 1;
        if hops > numNodes
            disp('!!! Зацикливание маршрута !!!');
            break
        end
    end
    if node == endNode
        fprintf('Доставлено %d\n', endNode);
    end
end

%% ?? === Визуализация (старый и новый путь) ===
figure; hold on; axis equal
plot(coords(:,1), coords(:,2), 'ko', 'MarkerFaceColor','g');
% Подписи узлов
for i = 1:numNodes
    text(coords(i,1)+8, coords(i,2)-8, num2str(i), ...
        'FontSize',11, 'FontWeight','bold','Color','k', ...
        'HorizontalAlignment','center', 'BackgroundColor','w');
end
% Ребра (соседства)
for i=1:numNodes
    c = coords(i,:);
    nbrs = neighbors{i};
    for n = nbrs
        plot([c(1) coords(n,1)], [c(2) coords(n,2)], 'Color',[0.85 0.85 0.85]);
    end
end
% Первый найденный (красный) маршрут
if exist('path','var') && ~isempty(path)
    for k = 1:numel(path)-1
        plot(coords(path(k:k+1),1), coords(path(k:k+1),2), 'r-', 'LineWidth',2);
        dx = coords(path(k+1),1) - coords(path(k),1);
        dy = coords(path(k+1),2) - coords(path(k),2);
        quiver(coords(path(k),1), coords(path(k),2), dx, dy, ...
            0.92, 'Color','r','LineWidth',2,'MaxHeadSize',0.7);
    end
end
% Новый маршрут (синий пунктир)
if exist('path2','var') && ~isempty(path2)
    for k = 1:numel(path2)-1
        plot(coords(path2(k:k+1),1), coords(path2(k:k+1),2), 'b:', 'LineWidth',2);
        dx = coords(path2(k+1),1) - coords(path2(k),1);
        dy = coords(path2(k+1),2) - coords(path2(k),2);
        quiver(coords(path2(k),1), coords(path2(k),2), dx, dy, ...
            0.92, 'Color','b','LineWidth',2,'MaxHeadSize',0.7);
    end
end
plot(coords(startNode,1), coords(startNode,2), 'rs','MarkerFaceColor','r','MarkerSize',14)
plot(coords(endNode,1), coords(endNode,2), 'bs','MarkerFaceColor','b','MarkerSize',14)
title(sprintf('AODV: Путь %d -> %d — красный: старый, синий пунктир: обновлённый', startNode, endNode))
hold off

%% === 1. Поиск маршрута 3 -> 13 ===
startNode_313 = 3;
endNode_313 = 13;
% Новый BFS
visited = false(numNodes,1);
parent  = zeros(numNodes,1);
hopCount = Inf(numNodes,1);
queue = startNode_313;
visited(startNode_313) = true;
hopCount(startNode_313) = 0;
pathFound_313 = false;

while ~isempty(queue)
    curr = queue(1); queue(1) = [];
    if curr == endNode_313
        pathFound_313 = true; break;
    end
    for n = neighbors{curr}
        if ~visited(n)
            visited(n) = true;
            parent(n) = curr;
            hopCount(n) = hopCount(curr) + 1;
            queue(end+1) = n;
        end
    end
end

% Восстановить путь
if pathFound_313
    path_313 = endNode_313;
    while path_313(1) ~= startNode_313
        path_313 = [parent(path_313(1)), path_313];
    end
else
    path_313 = [];
    disp('Путь 3 -> 13 не найден!');
end

figure; hold on; axis equal;
title('AODV: Путь 3 -> 13');
plot(coords(:,1), coords(:,2), 'ko', 'MarkerFaceColor','g');
for i = 1:numNodes
    text(coords(i,1)+8, coords(i,2)-8, num2str(i), ...
        'FontSize',11, 'FontWeight','bold','Color','k', ...
        'HorizontalAlignment','center', 'BackgroundColor','w');
end
for i=1:numNodes
    c = coords(i,:);
    nbrs = neighbors{i};
    for n = nbrs
        plot([c(1) coords(n,1)], [c(2) coords(n,2)], 'Color',[0.85 0.85 0.85]);
    end
end
if ~isempty(path_313)
    for k = 1:numel(path_313)-1
        plot(coords(path_313(k:k+1),1), coords(path_313(k:k+1),2), 'b-', 'LineWidth',2);
        dx = coords(path_313(k+1),1) - coords(path_313(k),1);
        dy = coords(path_313(k+1),2) - coords(path_313(k),2);
        quiver(coords(path_313(k),1), coords(path_313(k),2), dx, dy, ...
            0.92, 'Color','b','LineWidth',2,'MaxHeadSize',0.7);
    end
    plot(coords(startNode_313,1), coords(startNode_313,2), ...
        'rs','MarkerFaceColor','r','MarkerSize',14)
    plot(coords(endNode_313,1), coords(endNode_313,2), ...
        'bs','MarkerFaceColor','b','MarkerSize',14)
end
hold off;

%% === 2. Ещё раз поиск 1 -> 15 (повторный, как бы "нет кэша у AODV") ===
visited = false(numNodes,1);
parent  = zeros(numNodes,1);
hopCount = Inf(numNodes,1);
queue = 1;
visited(1) = true;
hopCount(1) = 0;
pathFound_repeat = false;
while ~isempty(queue)
    curr = queue(1); queue(1) = [];
    if curr == 15
        pathFound_repeat = true; break;
    end
    for n = neighbors{curr}
        if ~visited(n)
            visited(n) = true;
            parent(n) = curr;
            hopCount(n) = hopCount(curr) + 1;
            queue(end+1) = n;
        end
    end
end
if pathFound_repeat
    path_repeat = 15;
    while path_repeat(1) ~= 1
        path_repeat = [parent(path_repeat(1)), path_repeat];
    end
else
    path_repeat = [];
    disp('Второй поиск 1->15: Путь не найден!');
end

figure; hold on; axis equal;
title('AODV: Второй поиск 1 -> 15');
plot(coords(:,1), coords(:,2), 'ko', 'MarkerFaceColor','g');
for i = 1:numNodes
    text(coords(i,1)+8, coords(i,2)-8, num2str(i), ...
        'FontSize',11, 'FontWeight','bold','Color','k', ...
        'HorizontalAlignment','center', 'BackgroundColor','w');
end
for i=1:numNodes
    c = coords(i,:);
    nbrs = neighbors{i};
    for n = nbrs
        plot([c(1) coords(n,1)], [c(2) coords(n,2)], 'Color',[0.85 0.85 0.85]);
    end
end
if ~isempty(path_repeat)
    for k = 1:numel(path_repeat)-1
        plot(coords(path_repeat(k:k+1),1), coords(path_repeat(k:k+1),2), 'm-', 'LineWidth',2);
        dx = coords(path_repeat(k+1),1) - coords(path_repeat(k),1);
        dy = coords(path_repeat(k+1),2) - coords(path_repeat(k),2);
        quiver(coords(path_repeat(k),1), coords(path_repeat(k),2), dx, dy, ...
            0.92, 'Color','m','LineWidth',2,'MaxHeadSize',0.7);
    end
    plot(coords(1,1), coords(1,2), 'rs','MarkerFaceColor','r','MarkerSize',14)
    plot(coords(15,1), coords(15,2), 'bs','MarkerFaceColor','b','MarkerSize',14)
end
hold off;

%% === 3. Разрыв второй связи на маршруте 1 -> 15 ===
neighbors_broken = neighbors;
broken_edge = [];
if ~isempty(path_repeat) && length(path_repeat)>=3   % если путь нашелся и есть вторая связь
    a = path_repeat(2); b = path_repeat(3);
    neighbors_broken{a}(neighbors_broken{a}==b) = [];
    neighbors_broken{b}(neighbors_broken{b}==a) = [];
    broken_edge = [a, b];
end

figure; hold on; axis equal;
title('AODV: маршрут 1->15 с разрывом 2-й связи');
plot(coords(:,1), coords(:,2), 'ko', 'MarkerFaceColor','g');
for i = 1:numNodes
    text(coords(i,1)+8, coords(i,2)-8, num2str(i), ...
        'FontSize',11, 'FontWeight','bold','Color','k', ...
        'HorizontalAlignment','center', 'BackgroundColor','w');
end
for i=1:numNodes
    c = coords(i,:);
    nbrs = neighbors_broken{i};
    for n = nbrs
        plot([c(1) coords(n,1)], [c(2) coords(n,2)], 'Color',[0.85 0.85 0.85]);
    end
end
if ~isempty(path_repeat)
    for k = 1:numel(path_repeat)-1
        plot(coords(path_repeat(k:k+1),1), coords(path_repeat(k:k+1),2), ...
            'm-', 'LineWidth',2);
    end
    % Отмечаем разорванное ребро крестиком
    if ~isempty(broken_edge)
        xm = (coords(broken_edge(1),1) + coords(broken_edge(2),1))/2;
        ym = (coords(broken_edge(1),2) + coords(broken_edge(2),2))/2;
        plot(xm, ym, 'rx','MarkerSize',13,'LineWidth',3);
    end
    plot(coords(1,1), coords(1,2), 'rs','MarkerFaceColor','r','MarkerSize',14)
    plot(coords(15,1), coords(15,2), 'bs','MarkerFaceColor','b','MarkerSize',14)
end
hold off;

%% === 4. Новый поиск 1->15 после разрыва ===
visited = false(numNodes,1);
parent  = zeros(numNodes,1);
hopCount = Inf(numNodes,1);
queue = 1;
visited(1) = true;
hopCount(1) = 0;
pathFound_broken = false;
while ~isempty(queue)
    curr = queue(1); queue(1) = [];
    if curr == 15
        pathFound_broken = true; break;
    end
    for n = neighbors_broken{curr}
        if ~visited(n)
            visited(n) = true;
            parent(n) = curr;
            hopCount(n) = hopCount(curr) + 1;
            queue(end+1) = n;
        end
    end
end

if pathFound_broken
    path_broken = 15;
    while path_broken(1) ~= 1
        path_broken = [parent(path_broken(1)), path_broken];
    end
else
    path_broken = [];
    disp('После разрыва: маршрут 1->15 не найден!');
end

figure; hold on; axis equal;
title('AODV: Новый поиск 1->15 после разрыва');
plot(coords(:,1), coords(:,2), 'ko', 'MarkerFaceColor','g');
for i = 1:numNodes
    text(coords(i,1)+8, coords(i,2)-8, num2str(i), ...
        'FontSize',11,'FontWeight','bold','Color','k', ...
        'HorizontalAlignment','center','BackgroundColor','w');
end
for i=1:numNodes
    c = coords(i,:);
    nbrs = neighbors_broken{i};
    for n = nbrs
        plot([c(1) coords(n,1)], [c(2) coords(n,2)], 'Color',[.85 .85 .85]);
    end
end
if ~isempty(path_broken)
    for k = 1:numel(path_broken)-1
        plot(coords(path_broken(k:k+1),1), coords(path_broken(k:k+1),2), 'r-', 'LineWidth',2);
        dx = coords(path_broken(k+1),1) - coords(path_broken(k),1);
        dy = coords(path_broken(k+1),2) - coords(path_broken(k),2);
        quiver(coords(path_broken(k),1), coords(path_broken(k),2), dx, dy, ...
            0.92, 'Color','r','LineWidth',2,'MaxHeadSize',0.7);
    end
    plot(coords(1,1), coords(1,2), 'rs','MarkerFaceColor','r','MarkerSize',14)
    plot(coords(15,1), coords(15,2),'bs','MarkerFaceColor','b','MarkerSize',14)
end
hold off;

%% === 5. Поиск маршрута 5->25 после разрыва ===
startNode_525 = 5;
endNode_525 = 25;
visited = false(numNodes,1);
parent  = zeros(numNodes,1);
hopCount = Inf(numNodes,1);
queue = startNode_525;
visited(startNode_525) = true;
hopCount(startNode_525) = 0;
pathFound_525 = false;

while ~isempty(queue)
    curr = queue(1); queue(1) = [];
    if curr == endNode_525
        pathFound_525 = true; break;
    end
    for n = neighbors_broken{curr}
        if ~visited(n)
            visited(n) = true;
            parent(n) = curr;
            hopCount(n) = hopCount(curr) + 1;
            queue(end+1) = n;
        end
    end
end

if pathFound_525
    path_525 = endNode_525;
    while path_525(1) ~= startNode_525
        path_525 = [parent(path_525(1)), path_525];
    end
else
    path_525 = [];
    disp('Путь 5->25 не найден!');
end

figure; hold on; axis equal;
title('AODV: Поиск 5->25 после разрыва');
plot(coords(:,1), coords(:,2), 'ko', 'MarkerFaceColor','g');
for i = 1:numNodes
    text(coords(i,1)+8, coords(i,2)-8, num2str(i), ...
        'FontSize',11,'FontWeight','bold','Color','k', ...
        'HorizontalAlignment','center','BackgroundColor','w');
end
for i=1:numNodes
    c = coords(i,:);
    nbrs = neighbors_broken{i};
    for n = nbrs
        plot([c(1) coords(n,1)], [c(2) coords(n,2)], 'Color',[0.85 0.85 0.85]);
    end
end
if ~isempty(path_525)
    for k = 1:numel(path_525)-1
        plot(coords(path_525(k:k+1),1), coords(path_525(k:k+1),2), 'g-', 'LineWidth',2);
        dx = coords(path_525(k+1),1) - coords(path_525(k),1);
        dy = coords(path_525(k+1),2) - coords(path_525(k),2);
        quiver(coords(path_525(k),1), coords(path_525(k),2), dx, dy, ...
            0.92, 'Color','g','LineWidth',2,'MaxHeadSize',0.7);
    end
    plot(coords(startNode_525,1), coords(startNode_525,2), ...
        'rs','MarkerFaceColor','r','MarkerSize',14)
    plot(coords(endNode_525,1), coords(endNode_525,2), ...
        'bs','MarkerFaceColor','b','MarkerSize',14)
end
hold off;