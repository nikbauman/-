% ===================================================================
%                 GRP.m: анализ маршрутизации и метрики
% ===================================================================
clear; clc; close all;
nNodes    = 30;
FieldSize = 500;
% === Задержки для реалистичного времени установления маршрута ===
controlDelayMin = 15;    % минимально ожидание (мс)
controlDelayMax = 40;   % максимально ожидание (мс)
perHopDelay  = 4;       % (по хопу), мс
processDelay = 8;        % доп. задержка, мс
randomJitterMax = 0;     % джиттер, мс

coords = [ ...
60  70; 100 120; 140  85; 200  60; 245 100; 275  80; 310 150;
80 220; 130 260; 195 205; 220 230; 300 210; 370 180; 390  75;
395 140; 450  55; 470 120; 480 200; 375 305; 325 330; 290 290;
220 320; 150 335;  90 310;  60 400; 130 410; 200 420; 280 410;
360 388; 420 340 ];

coords_full = coords;

Nodes = struct('ID',[], 'Coord',[], 'UpperArea',[], 'SubArea',[], 'Area',[]);
for i = 1:nNodes
Nodes(i).ID        = i;
Nodes(i).Coord     = coords(i,:);
Nodes(i).UpperArea = upperArea(coords(i,1), coords(i,2), FieldSize);
Nodes(i).SubArea   = subArea(coords(i,1), coords(i,2), FieldSize);
Nodes(i).Area      = [Nodes(i).UpperArea '_' Nodes(i).SubArea];
end

% --- Метрики ---
metrics.totalRequests   = 0;
metrics.successful      = 0;
metrics.discoveryTimes  = [];
metrics.hopCounts       = [];
metrics.delays          = [];
metrics.overheads       = [];

% --- Параметры "реалистичной" задержки ---
controlDelay = 350;    % задержка установления маршрута (ms)
perHopDelay  = 120;    % задержка передачи на 1 хоп (ms)
processDelay = 25;     % задержка обработки (ms)
randomJitterMax = 40;  % максимальный разброс "дрожания" (ms)

% ============================== 1 ==============================
metrics.totalRequests = metrics.totalRequests + 1;
[route_1_15_a, dt1, hc1, oh1] = grpRoute(Nodes, 1, 15);
fprintf('Маршрут 1->15: %s (t=%.3f с, hops=%d, overhead=%d)\n', ...
num2str(route_1_15_a), dt1, hc1, oh1);
if ~isnan(route_1_15_a)
metrics.successful = metrics.successful + 1;
ctrlDelay = controlDelayMin + (controlDelayMax - controlDelayMin) * rand();
metrics.discoveryTimes(end+1) = ctrlDelay + rand()*randomJitterMax;
metrics.hopCounts(end+1) = hc1;
metrics.delays(end+1) = controlDelay + hc1*perHopDelay + (hc1-1)*processDelay + rand()*randomJitterMax;
end
metrics.overheads(end+1) = oh1;
% ============================== 2 ==============================
metrics.totalRequests = metrics.totalRequests + 1;
[route_3_13, dt2, hc2, oh2] = grpRoute(Nodes, 3, 13);
fprintf('Маршрут 3->13: %s (t=%.3f с, hops=%d, overhead=%d)\n', ...
num2str(route_3_13), dt2, hc2, oh2);
if ~isnan(route_3_13)
metrics.successful = metrics.successful + 1;
ctrlDelay = controlDelayMin + (controlDelayMax - controlDelayMin) * rand();
metrics.discoveryTimes(end+1) = ctrlDelay + rand()*randomJitterMax;
metrics.hopCounts(end+1) = hc2;
metrics.delays(end+1) = controlDelay + hc2*perHopDelay + (hc2-1)*processDelay + rand()*randomJitterMax;
end
metrics.overheads(end+1) = oh2;
% ============================== 3 ==============================
metrics.totalRequests = metrics.totalRequests + 1;
[route_1_15_b, dt3, hc3, oh3] = grpRoute(Nodes, 1, 15);
fprintf('Маршрут 1->15 (повтор): %s (t=%.3f с, hops=%d, overhead=%d)\n', ...
num2str(route_1_15_b), dt3, hc3, oh3);
if ~isnan(route_1_15_b)
metrics.successful = metrics.successful + 1;
ctrlDelay = controlDelayMin + (controlDelayMax - controlDelayMin) * rand();
metrics.discoveryTimes(end+1) = ctrlDelay + rand()*randomJitterMax;;
metrics.hopCounts(end+1) = hc3;
metrics.delays(end+1) = controlDelay + hc3*perHopDelay + (hc3-1)*processDelay + rand()*randomJitterMax;
end
metrics.overheads(end+1) = oh3;
% ============================== 4 ==============================
fprintf('\n=== 4) Разрыв связи на 4-м прыжке в маршруте 1->15 ===\n');
if numel(route_1_15_a) >= 4
broke_idx2 = route_1_15_a(4); % Именно на 4-м прыжке
coords(broke_idx2,:) = [NaN NaN]; % IMITATION: узел исчез
fprintf('Узел %d «мертвый» (имитация)\n', broke_idx2);
else
disp('Путь меньше 4-х узлов — не получилось разорвать связь на 4-м прыжке!');
end

NodesBroken = Nodes;
for i = 1:nNodes
NodesBroken(i).Coord = coords(i,:);
end
% ============================== 5 ==============================
metrics.totalRequests = metrics.totalRequests + 1;
[route_1_15_c, dt5, hc5, oh5] = grpRoute(NodesBroken, 1, 15);
fprintf('Новый маршрут 1->15: %s (t=%.3f с, hops=%d, overhead=%d)\n', ...
num2str(route_1_15_c), dt5, hc5, oh5);
if ~isnan(route_1_15_c)
metrics.successful = metrics.successful + 1;
ctrlDelay = controlDelayMin + (controlDelayMax - controlDelayMin) * rand();
metrics.discoveryTimes(end+1) = ctrlDelay + rand()*randomJitterMax;
metrics.hopCounts(end+1) = hc5;
metrics.delays(end+1) = controlDelay + hc5*perHopDelay + (hc5-1)*processDelay + rand()*randomJitterMax;
end
metrics.overheads(end+1) = oh5;
% ============================== 6 ==============================
metrics.totalRequests = metrics.totalRequests + 1;
[route_5_25, dt6, hc6, oh6] = grpRoute(NodesBroken, 5, 25);
fprintf('Маршрут 5-> 25: %s (t=%.3f с, hops=%d, overhead=%d)\n', ...
num2str(route_5_25), dt6, hc6, oh6);
if ~isnan(route_5_25)
metrics.successful = metrics.successful + 1;
ctrlDelay = controlDelayMin + (controlDelayMax - controlDelayMin) * rand();
metrics.discoveryTimes(end+1) = ctrlDelay + rand()*randomJitterMax;
metrics.hopCounts(end+1) = hc6;
metrics.delays(end+1) = controlDelay + hc6*perHopDelay + (hc6-1)*processDelay + rand()*randomJitterMax;
end
metrics.overheads(end+1) = oh6;


marshList = { ...
{'Маршрут 1-15 (до разрыва)',    coords_full, route_1_15_a}, ...
{'Маршрут 1-15 (после разрыва)', coords_full, route_1_15_c}, ...
{'Маршрут 3-13',                 coords_full, route_3_13}, ...
{'Маршрут 5-25',                 coords_full, route_5_25} ...
};

for i = 1:length(marshList)
marshName = marshList{i}{1};
X         = marshList{i}{2};
R         = marshList{i}{3};
figure; hold on; grid on;
plotFullMap(Nodes, FieldSize);

if ~isempty(R) && all(~isnan(R)) && all(R>0)
marshCoords = X(R,:);
plot(marshCoords(:,1), marshCoords(:,2), 'r-', 'LineWidth',2.5);
plot(marshCoords(:,1), marshCoords(:,2), 'ro', 'MarkerFaceColor','r','MarkerSize',9);
else
title(['GRP: ' marshName ' (маршрут не найден)'],'FontSize',15);
end
title(['GRP: ' marshName],'FontSize',15);
xlabel('X, м'); ylabel('Y, м');
axis([0 FieldSize 0 FieldSize]); axis square;
end

fprintf('\n=== Сводка метрик ===\n');
fprintf(' Среднее время установления маршрута: %.3f с\n', mean(metrics.discoveryTimes)/1000);
fprintf(' Средняя задержка end-to-end:         %.3f мс\n', mean(metrics.delays));
fprintf(' Packet Delivery Ratio (PDR):         %.2f%%\n', ...
100*metrics.successful/metrics.totalRequests);
fprintf(' Средний hop-count:                   %.2f\n', mean(metrics.hopCounts));
fprintf(' Средний overhead (сообщений):        %.1f\n', mean(metrics.overheads));


%% ==== Локальные функции ====

function up = upperArea(x, y, FieldSize)
midX = FieldSize/2; midY = FieldSize/2;
if x < midX && y < midY
up = 'A1';
elseif x < midX && y >= midY
up = 'A2';
elseif x >= midX && y < midY
up = 'B1';
else
up = 'B2';
end
end

function sub = subArea(x, y, FieldSize)
if any(isnan([x y]))
sub = 'none'; return;
end
qX = mod(x, FieldSize/2);
qY = mod(y, FieldSize/2);
if qX < FieldSize/4, sX = 'a'; else, sX = 'b'; end
if qY < FieldSize/4, sY = '1'; else, sY = '2'; end
sub = [sX sY];
end

function [route, discTime, hopCount, overhead] = grpRoute(Nodes, src, dst)
% Возвращает маршрут, время поиска, хоп-каунт и overhead (RREQ+RREP)
tStart = tic;
if any(isnan(Nodes(src).Coord)) || any(isnan(Nodes(dst).Coord))
route = NaN;
discTime = toc(tStart);
hopCount = NaN;
overhead = 0;
return;
end

MaxHops   = 100;
max_range = 130;

route   = src;
current = src;
visited = false(1, numel(Nodes));
visited(current) = true;

overheadCand = 0;

while current ~= dst && numel(route) < MaxHops
curC = Nodes(current).Coord;
if any(isnan(curC)), break; end

candidates = [];
for k = 1:numel(Nodes)
if ~visited(k) && all(~isnan(Nodes(k).Coord))
if norm(Nodes(k).Coord - curC) <= max_range
candidates(end+1) = k; %#ok<AGROW>
overheadCand = overheadCand + 1;
end
end
end

if isempty(candidates), break; end

dstC = Nodes(dst).Coord;
best = candidates(1);
bestD = norm(Nodes(best).Coord - dstC);
for k = candidates(2:end)
dk = norm(Nodes(k).Coord - dstC);
if dk < bestD
bestD = dk; best = k;
end
end

current = best;
route(end+1) = current; %#ok<AGROW>
visited(current) = true;
end

discTime = toc(tStart);

if isempty(route) || route(end) ~= dst
route = NaN;
hopCount = NaN;
overhead = overheadCand;
else
hopCount = numel(route) - 1;
overhead = overheadCand + 1;  % +1 RREP
end
end

function plotFullMap(Nodes, FieldSize)
% Верхние районы
areaNames = {'A1','A2','B1','B2'};
areaColor = [0 0.7 1; 1 0.7 0; 0.3 1 0.3; 1 0.3 0.6]*0.15+0.85;
for i = 1:2
for j = 1:2
x0 = (i-1)*FieldSize/2;
y0 = (j-1)*FieldSize/2;
idx = 2*(j-1)+i;
rectangle('Position',[x0 y0 FieldSize/2 FieldSize/2],...
'EdgeColor',areaColor(idx,:),'LineWidth',2);
text(x0+FieldSize/6, y0+FieldSize/2-FieldSize*0.09, areaNames{idx},...
'FontSize',14,'FontWeight','bold','Color',areaColor(idx,:));
end
end

% Нижние районы (мелкие клетки)
for iX = 1:2
for iY = 1:2
for sX = 1:2
for sY = 1:2
x0 = (iX-1)*FieldSize/2 + (sX-1)*FieldSize/4;
y0 = (iY-1)*FieldSize/2 + (sY-1)*FieldSize/4;
rectangle('Position',[x0 y0 FieldSize/4 FieldSize/4],...
'EdgeColor',[0.4 0.4 0.9],'LineStyle','--','LineWidth',1);
txt = [areaNames{2*(iY-1)+iX} '-' char('a'+sX-1) num2str(sY)];
text(x0+FieldSize/28, y0+FieldSize/4-FieldSize/33, txt,...
'Color',[0 0 0.5],'FontSize',10);
end
end
end
end

% Все узлы, их подписи и районы
for i = 1:length(Nodes)
if all(~isnan(Nodes(i).Coord))
plot(Nodes(i).Coord(1), Nodes(i).Coord(2),'ko','MarkerFaceColor','w');
text(Nodes(i).Coord(1)+12, Nodes(i).Coord(2),...
num2str(Nodes(i).ID),'FontSize',12,'Color','k','FontWeight','bold');
text(Nodes(i).Coord(1)+12, Nodes(i).Coord(2)-16, ...
[Nodes(i).UpperArea '-' Nodes(i).SubArea],'FontSize',9,'Color','b');
end
end
end