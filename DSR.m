numNodes = 30;
rng(1);
maxDist = 150; % Радиус связи
maxHops = 10;
while true
nodeCoords = [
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
edges = [];
for i = 1:numNodes
for j = i+1:numNodes
if norm(nodeCoords(i,:) - nodeCoords(j,:)) < maxDist
edges = [edges; i j];
end
end
end
if isempty(edges)
continue
end
Gtry = graph(edges(:,1), edges(:,2));
if numedges(Gtry) > 0 && all(conncomp(Gtry)==1)
break
end
end

G = Gtry;
routeCache = cell(1, numNodes);

figure;
scatter(nodeCoords(:,1), nodeCoords(:,2), 80, 'b', 'filled'); hold on;
for ni = 1:numNodes
    text(nodeCoords(ni,1)+8, nodeCoords(ni,2), num2str(ni), 'FontWeight', 'bold', 'Color', 'k');
end
axis([0 500 0 500]);
grid on;
xlabel('X (м)');
ylabel('Y (м)');
title('Расположение всех узлов (без связей)');
hold off;

src1 = 1; dst1 = 15; src2 = 3; dst2 = 13; src3 = 5; dst3 = 25;

% === Метрики ===
RouteDiscoveryTimes = [];           % 1
EndToEndDelays = [];                % 2
NumSentPackets = 0;                 % 3 (для PDR)
NumDeliveredPackets = 0;            % 3 (для PDR)
TotalControlMessages = 0;           % 4 (overhead)
AllRouteHops = [];                  % 5

%% 1) Найти маршрут от 1 до 15
fprintf('\n======== 1. Маршрут от 1 до 15 ========\n');
[success1, route1, routeCache, tRD, cMsgs] = TryRoute_METRIC(G, src1, dst1, routeCache, maxHops);
RouteDiscoveryTimes(end+1) = tRD;
TotalControlMessages = TotalControlMessages + cMsgs;
NumSentPackets = NumSentPackets + 1;
if success1
NumDeliveredPackets = NumDeliveredPackets + 1;
delay = tRD + length(route1)*0.01 + 0.01;
EndToEndDelays(end+1) = delay;
AllRouteHops(end+1) = length(route1)-1;
figure;
h1 = plot(G, ...
'XData', nodeCoords(:,1), ...
'YData', nodeCoords(:,2), ...
'NodeLabel', 1:numNodes, ...
'EdgeColor', [0.5 0.5 0.5], ...
'LineWidth',1.5, ...
'MarkerSize',5);
axis([0 500 0 500]);
grid on;
xlabel('X (м)');
ylabel('Y (м)');

% Дальше — идёт highlight и title, если нужно:
highlight(h1, route1, 'EdgeColor', 'b', 'LineWidth', 3, 'NodeColor','r');
title('Маршрут от 1 до 15');
highlight(h1, route1, 'EdgeColor', 'b', 'LineWidth', 3, 'NodeColor','r');
title('Маршрут от 1 до 15');
end
pause(1);

%% 2) Найти маршрут от 3 до 13
fprintf('\n======== 2. Маршрут от 3 до 13 ========\n');
[success2, route2, routeCache, tRD, cMsgs] = TryRoute_METRIC(G, src2, dst2, routeCache, maxHops);
RouteDiscoveryTimes(end+1) = tRD;
TotalControlMessages = TotalControlMessages + cMsgs;
NumSentPackets = NumSentPackets + 1;
if success2
NumDeliveredPackets = NumDeliveredPackets + 1;
delay = tRD + length(route2)*0.01 + 0.01;
EndToEndDelays(end+1) = delay;
AllRouteHops(end+1) = length(route2)-1;
figure;
h5 = plot(G, ...
'XData', nodeCoords(:,1), ...
'YData', nodeCoords(:,2), ...
'NodeLabel',1:numNodes, ...
'EdgeColor', [0.5 0.5 0.5], ...
'LineWidth',1.5, ...
'MarkerSize',5);
axis([0 500 0 500]);
grid on;
xlabel('X (м)');
ylabel('Y (м)');
highlight(h5, route2, 'EdgeColor', [0 0.7 0], 'LineWidth', 3, 'NodeColor','r');
title('Маршрут от 3 до 13');highlight(h5, route2, 'EdgeColor', [0 0.7 0], 'LineWidth', 3, 'NodeColor','r');
title('Маршрут от 3 до 13');
end
pause(1);

%% 3) Проверяем работу кэша: повторный поиск от 1 до 15
fprintf('\n======== 3. Маршрут от 1 до 15 (проверка кэша) ========\n');
[~, route1b, routeCache, tRD, cMsgs] = TryRoute_METRIC(G, src1, dst1, routeCache, maxHops);
RouteDiscoveryTimes(end+1) = tRD;
TotalControlMessages = TotalControlMessages + cMsgs;
NumSentPackets = NumSentPackets + 1;
if ~isempty(route1b)
NumDeliveredPackets = NumDeliveredPackets + 1;
delay = tRD + length(route1b)*0.01 + 0.01;
EndToEndDelays(end+1) = delay;
AllRouteHops(end+1) = length(route1b)-1;
end

%% 4) Имитация обрыва связи на маршруте от 1 до 15
if success1 && length(route1) > 2
failIdx = 2;
failLink = [route1(failIdx), route1(failIdx+1)];
fprintf('\n======== 4. Обрыв связи между %d и %d ========\n', failLink(1), failLink(2));
G = rmedge(G, failLink(1), failLink(2));
figure;
h3 = plot(G, ...
'XData', nodeCoords(:,1), ...
'YData', nodeCoords(:,2), ...
'NodeLabel',1:numNodes, ...
'EdgeColor', [0.5 0.5 0.5], ...
'LineWidth',1.5, ...
'MarkerSize',5);
axis([0 500 0 500]);
grid on;
xlabel('X (м)');
ylabel('Y (м)');

highlight(h3, route1, 'EdgeColor', [1 0.7 0.2], 'LineWidth', 2, 'NodeColor','r');
highlight(h3, [failLink(1), failLink(2)], 'EdgeColor', [0.9 0 0], 'LineWidth', 6);
title(sprintf('Обрыв между %d и %d', failLink(1), failLink(2)));
pause(1);

%% 5) Поиск нового маршрута (Route Maintenance)
fprintf('\n======== 5. Route Maintenance: новый маршрут от 1 до 15 ========\n');
[RMsuccess, finalRoute, routeCache, tRD, cMsgs] = SendPacketWithMaintenance_METRIC(G, route1, routeCache, dst1, maxHops);
RouteDiscoveryTimes(end+1) = tRD;
TotalControlMessages = TotalControlMessages + cMsgs;
NumSentPackets = NumSentPackets + 1;
if RMsuccess
NumDeliveredPackets = NumDeliveredPackets + 1;
delay = tRD + length(finalRoute)*0.01 + 0.01;
EndToEndDelays(end+1) = delay;
AllRouteHops(end+1) = length(finalRoute)-1;
figure;
h4 = plot(G, ...
'XData', nodeCoords(:,1), ...
'YData', nodeCoords(:,2), ...
'NodeLabel',1:numNodes, ...
'EdgeColor', [0.5 0.5 0.5], ...
'LineWidth',1.5, ...
'MarkerSize',5);
axis([0 500 0 500]);
grid on;
xlabel('X (м)');
ylabel('Y (м)');

highlight(h4, finalRoute, 'EdgeColor', 'm', 'LineWidth', 3, 'NodeColor','r');
title('Восстановленный маршрут от 1 до 15');
end
else
fprintf('Слишком много/мало узлов в маршруте для демонстрации обрыва.\n');
end

%% 5) Найти маршрут от 5 до 25
fprintf('\n======== 1. Маршрут от 5 до 25 ========\n');
[success1, route1, routeCache, tRD, cMsgs] = TryRoute_METRIC(G, src3, dst3, routeCache, maxHops);
RouteDiscoveryTimes(end+1) = tRD;
TotalControlMessages = TotalControlMessages + cMsgs;
NumSentPackets = NumSentPackets + 1;
if success1
NumDeliveredPackets = NumDeliveredPackets + 1;
delay = tRD + length(route1)*0.01 + 0.01;
EndToEndDelays(end+1) = delay;
AllRouteHops(end+1) = length(route1)-1;
figure;
h5 = plot(G, ...
'XData', nodeCoords(:,1), ...
'YData', nodeCoords(:,2), ...
'NodeLabel',1:numNodes, ...
'EdgeColor', [0.5 0.5 0.5], ...
'LineWidth',1.5, ...
'MarkerSize',5);
axis([0 500 0 500]);
grid on;
xlabel('X (м)');
ylabel('Y (м)');

highlight(h5, route1, 'EdgeColor', 'b', 'LineWidth', 3, 'NodeColor','r');
title('Маршрут от 5 до 25');
end
pause(1);

%% === ВЫВОД МЕТРИК ===
fprintf('\n\n========= ИТОГОВЫЕ МЕТРИКИ ==========\n');
fprintf('Скорость установления маршрута (Route Discovery Time): Среднее = %.4f с, Медиана = %.4f с\n', mean(RouteDiscoveryTimes), median(RouteDiscoveryTimes));
fprintf('Средняя задержка передачи пакета (Average End-to-End Delay): %.4f с\n', mean(EndToEndDelays));
fprintf('Packet Delivery Ratio (PDR): %.2f%% (%d/%d)\n', 100*NumDeliveredPackets/NumSentPackets, NumDeliveredPackets, NumSentPackets);
fprintf('Сетевой overhead (служебные сообщения): %d\n', TotalControlMessages);
fprintf('Средняя длина маршрута (Average Hop Count): %.2f\n', mean(AllRouteHops));

%% ========== ФУНКЦИИ ===============

function [success, route, cache, tRoute, controlMsgs] = TryRoute_METRIC(G, src, dst, cache, maxHops)
t0 = tic;
controlMsgs = 0;
fprintf('Ищу маршрут из %d в %d ...\n', src, dst);
if ~isempty(cache{src}) && any(cellfun(@(r) r(end)==dst, cache{src}))
fprintf('>>> Маршрут найден в КЭШЕ исходного узла!\n');
ind = find(cellfun(@(r) r(end)==dst, cache{src}),1);
route = cache{src}{ind};
success = true;
tRoute = toc(t0);
else
disp('Маршрут отсутствует в кэше. Запускается наводнение RREQ...');
[success, route, cache, msgs] = DSR_BlockScheme_RouteDiscovery_METRIC(G, src, dst, cache, maxHops);
controlMsgs = controlMsgs + msgs;
tRoute = toc(t0);
end
if success
fprintf('Маршрут: %s\n', mat2str(route));
end
end

function [success, route, cache, controlMsgs] = DSR_BlockScheme_RouteDiscovery_METRIC(G, src, dst, cache, maxHops)
queue = {[src]};
success = false; route = [];
controlMsgs = 0;
while ~isempty(queue)
curPath = queue{1}; queue(1) = [];
curNode = curPath(end);

% RREQ генерируется каждым новым соседом (условно)
controlMsgs = controlMsgs + 1;

if curNode == dst
route = curPath;
for i = 1:length(route)-1
from = route(i);
subroute = route(i:end);
if isempty(cache{from}) || ~any(cellfun(@(r) isequal(r,subroute), cache{from}))
cache{from}{end+1} = subroute;
end
end
% RREP по обратному пути (по количеству хопов)
controlMsgs = controlMsgs + length(route)-1;
success = true;
return;
end

if length(curPath) > maxHops
continue
end

if ~isempty(cache{curNode})
idx = find(cellfun(@(r) r(end)==dst, cache{curNode}),1);
if ~isempty(idx)
cacheRoute = cache{curNode}{idx};
route = [curPath, cacheRoute(2:end)];
for i = 1:length(route)-1
from = route(i);
subroute = route(i:end);
if isempty(cache{from}) || ~any(cellfun(@(r) isequal(r,subroute), cache{from}))
cache{from}{end+1} = subroute;
end
end
controlMsgs = controlMsgs + length(cacheRoute)-1;
success = true;
return;
end
end

nbrs = neighbors(G, curNode)';
for nextNode = nbrs
if ~ismember(nextNode, curPath)
queue{end+1} = [curPath, nextNode];
end
end
end
route = [];
end

function [success, route, cache, tRD, cMsgs] = SendPacketWithMaintenance_METRIC(G, fullRoute, cache, dst, maxHops)
t0 = tic; cMsgs = 0;
for i = 1:length(fullRoute)-1
curr = fullRoute(i); next = fullRoute(i+1);
if ~findedge(G, curr, next)
cache = deleteBrokenLinksFromCache(cache, curr, next);
cMsgs = cMsgs + length(fullRoute);
% Альтернативный маршрут?
if ~isempty(cache{fullRoute(1)})
inds = cellfun(@(r) r(end)==dst && isempty(findBrokenLinkInRoute(r, curr, next)), cache{fullRoute(1)});
idx = find(inds,1);
if ~isempty(idx)
[success, route, cache, tRD_new, cMsgs_new] = ...
SendPacketWithMaintenance_METRIC(G, cache{fullRoute(1)}{idx}, cache, dst, maxHops);
tRD = toc(t0) + tRD_new;
cMsgs = cMsgs + cMsgs_new;
return;
end
end
% Новый поиск маршрута (ИСПРАВЛЕНИЕ ЗДЕСЬ!)
[found, newRoute, cache, cMsgsRoute] = DSR_BlockScheme_RouteDiscovery_METRIC(G, fullRoute(1), dst, cache, maxHops*2);
cMsgs = cMsgs + cMsgsRoute;
tRD = toc(t0);
if found
[success, route, cache, tRDm, cMsgs_m] = ...
SendPacketWithMaintenance_METRIC(G, newRoute, cache, dst, maxHops);
tRD = tRD + tRDm;
cMsgs = cMsgs + cMsgs_m;
else
success = false; route = [];
end
return;
end
end
tRD = toc(t0);
success = true; route = fullRoute;
end

function cache = deleteBrokenLinksFromCache(cache, a, b)
for k = 1:numel(cache)
rmv = [];
for j = 1:numel(cache{k})
r = cache{k}{j};
if any(all([r(1:end-1)' r(2:end)'] == [a b], 2))
rmv(end+1) = j;
end
end
if ~isempty(rmv)
cache{k}(rmv) = [];
end
end
end

function res = findBrokenLinkInRoute(r, a, b)
res = any(all([r(1:end-1)' r(2:end)'] == [a b], 2));
end