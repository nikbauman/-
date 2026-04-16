function out = main_static_ideal_olsr()
clc; %clear;

%% =======================
%  Scenario: static + ideal (fixed coords)
%% =======================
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

pos = coords;
N = size(pos,1);

R = 180;                 % communication radius (m)
src = 1;
dst = 29;

Tsim = 10;               % seconds of DATA transmission (after route is ready)
dataRatePps = 10;        % packets per second
payloadBytes = 512;      % application payload bytes

adj = topology_from_coords(pos, R);

path = shortest_path_bfs(adj, src, dst);
if isempty(path)
    error('No path from src to dst with R=%.1f m. Increase R or check coords.', R);
end

fprintf('Path nodes: ');
fprintf('%d ', path);
fprintf('\n');
fprintf('Path hop count: %d\n', numel(path)-1);
for i=1:(numel(path)-1)
    u = path(i); v = path(i+1);
    d = norm(pos(u,:)-pos(v,:));
    fprintf('hop %d: %d -> %d  dist=%.2f m\n', i, u, v, d);
end

%% =======================
%  Wi-Fi airtime model (simplified)
%% =======================
wifi = struct();
wifi.Rb = 54e6;                 % bits/s
wifi.slot = 9e-6;
wifi.SIFS = 16e-6;
wifi.DIFS = 34e-6;
wifi.CWmin = 15;
wifi.preamble = 20e-6;
wifi.macHdrBytes = 34;
wifi.ackBytes = 14;
wifi.ipUdpBytes = 28;

%% =======================
%  OLSR model (simplified)
%  - Convergence: 1 HELLO per node + 1 TC per node
%  - Periodic overhead continues during DATA
%% =======================
olsr = struct();
olsr.HELLO_bytes = 40;      % protocol bytes only (simplified)
olsr.TC_bytes    = 48;      % protocol bytes only (simplified)
olsr.helloInt    = 2.0;     % seconds
olsr.tcInt       = 5.0;     % seconds

%% =======================
%  1) OLSR convergence (route setup time + overhead)
%% =======================
[tRouteReady, setupStats] = olsr_convergence_static_ideal(N, wifi, olsr);

%% =======================
%  2) DATA flow simulation (after convergence)
%% =======================
flow = struct();
flow.path = path;
flow.payloadBytes = payloadBytes;
flow.dataRatePps = dataRatePps;
flow.Tsim = Tsim;

dataStats = simulate_data_flow_shared_channel(flow, wifi, tRouteReady);

%% =======================
%  3) OLSR periodic overhead DURING data interval
%% =======================
periodicStats = olsr_periodic_overhead(N, wifi, olsr, Tsim);

% Totals (routing overhead = setup + periodic)
totalProtocolOverheadBytes = setupStats.protocolOverheadBytes + periodicStats.protocolOverheadBytes;
totalAirtimeOverheadSec    = setupStats.airtimeOverheadSec + periodicStats.airtimeOverheadSec;

%% =======================
%  Report
%% =======================
fprintf('\n=== STATIC + IDEAL (OLSR) ===\n');
fprintf('N=%d, R=%.1f m, src=%d, dst=%d\n', N, R, src, dst);
fprintf('Shortest path hops: %d\n', numel(path)-1);

fprintf('\n-- Route setup / convergence --\n');
fprintf('Route setup time: %.6f s\n', tRouteReady);
fprintf('Setup HELLO tx: %d, Setup TC tx: %d\n', setupStats.helloTx, setupStats.tcTx);
fprintf('Setup protocol overhead bytes: %d\n', setupStats.protocolOverheadBytes);
fprintf('Setup airtime overhead: %.6f s\n', setupStats.airtimeOverheadSec);

fprintf('\n-- Periodic routing overhead during DATA (Tsim=%.2f s) --\n', Tsim);
fprintf('HELLO tx: %d, TC tx: %d\n', periodicStats.helloTx, periodicStats.tcTx);
fprintf('Protocol overhead bytes: %d\n', periodicStats.protocolOverheadBytes);
fprintf('Airtime overhead: %.6f s\n', periodicStats.airtimeOverheadSec);

fprintf('\n-- DATA flow --\n');
fprintf('Packets generated: %d, delivered: %d, PDR: %.3f\n', ...
    dataStats.pktsGenerated, dataStats.pktsDelivered, dataStats.PDR);
fprintf('Mean E2E delay: %.6f s, Max E2E delay: %.6f s\n', ...
    dataStats.meanDelaySec, dataStats.maxDelaySec);
fprintf('DATA airtime: %.6f s\n', dataStats.airtimeDataSec);

fprintf('\n-- TOTAL (routing overhead + data) --\n');
fprintf('Total routing protocol overhead bytes: %d\n', totalProtocolOverheadBytes);
fprintf('Total routing airtime overhead: %.6f s\n', totalAirtimeOverheadSec);
fprintf('Total airtime (routing + data): %.6f s\n', totalAirtimeOverheadSec + dataStats.airtimeDataSec);

% ===== return metrics for comparison/export =====
out = struct();

% "route setup time" для OLSR = время сходимости (HELLO+TC в твоей модели)
out.routeSetupTimeSec = tRouteReady;

% Для единого формата таблицы (как у AODV) — но в OLSR нет RREQ/RREP
out.rreqTx = NaN;
out.rrepTx = NaN;

% Routing overhead: setup + periodic (ты это уже посчитал в total*)
out.routingOverheadBytes = totalProtocolOverheadBytes;
out.routingAirtimeOverheadSec = totalAirtimeOverheadSec;

% DATA stats
out.pktsGenerated = dataStats.pktsGenerated;
out.pktsDelivered = dataStats.pktsDelivered;
out.pdr = dataStats.PDR;

out.meanE2EDelaySec = dataStats.meanDelaySec;
out.maxE2EDelaySec  = dataStats.maxDelaySec;

out.dataAirtimeSec  = dataStats.airtimeDataSec;

% Total
out.totalAirtimeSec = totalAirtimeOverheadSec + dataStats.airtimeDataSec;
out.totalRoutingOverheadBytes = totalProtocolOverheadBytes;

end

%% ============================================================
function adj = topology_from_coords(pos, R)
N = size(pos,1);
adj = false(N,N);
for i=1:N
    for j=1:N
        if i==j, continue; end
        d = norm(pos(i,:)-pos(j,:));
        adj(i,j) = (d <= R);
    end
end
adj = adj & adj'; % undirected
end

%% ============================================================
function path = shortest_path_bfs(adj, s, t)
N = size(adj,1);
prev = zeros(N,1);
vis = false(N,1);
q = zeros(N,1); qh=1; qt=1;
q(qt)=s; vis(s)=true;

while qh<=qt
    u = q(qh); qh=qh+1;
    if u==t, break; end
    nbrs = find(adj(u,:));
    for v = nbrs
        if ~vis(v)
            vis(v)=true;
            prev(v)=u;
            qt=qt+1; q(qt)=v;
        end
    end
end

if ~vis(t)
    path = [];
    return;
end

path = t;
u = t;
while u ~= s
    u = prev(u);
    path = [u; path]; %#ok<AGROW>
end
path = path(:).';
end

%% ============================================================
function T = wifi_frame_service_time(bytes, wifi, type)
avgBackoff = (wifi.CWmin/2) * wifi.slot;
Taccess = wifi.DIFS + avgBackoff;
Ttx = wifi.preamble + (bytes*8)/wifi.Rb;

switch lower(type)
    case 'broadcast'
        T = Taccess + Ttx;
    case 'unicast'
        Tack = wifi.preamble + (wifi.ackBytes*8)/wifi.Rb;
        T = Taccess + Ttx + wifi.SIFS + Tack;
    otherwise
        error('Unknown type');
end
end

%% ============================================================
% OLSR convergence model:
%  - 1 HELLO from each node (neighbor discovery)
%  - 1 TC from each node (topology dissemination)
% Route is considered available after these broadcasts finish.
%% ============================================================
function [tRouteReady, stats] = olsr_convergence_static_ideal(N, wifi, olsr)

tCh = 0;
protocolOverheadBytes = 0;
airtimeOverheadSec = 0;

helloTx = N;
tcTx = N;

helloFrameBytes = wifi.macHdrBytes + wifi.ipUdpBytes + olsr.HELLO_bytes;
tcFrameBytes    = wifi.macHdrBytes + wifi.ipUdpBytes + olsr.TC_bytes;

% HELLO phase
tHello = wifi_frame_service_time(helloFrameBytes, wifi, 'broadcast');
tCh = tCh + N * tHello;
airtimeOverheadSec = airtimeOverheadSec + N * tHello;
protocolOverheadBytes = protocolOverheadBytes + N * olsr.HELLO_bytes;

% TC phase
tTC = wifi_frame_service_time(tcFrameBytes, wifi, 'broadcast');
tCh = tCh + N * tTC;
airtimeOverheadSec = airtimeOverheadSec + N * tTC;
protocolOverheadBytes = protocolOverheadBytes + N * olsr.TC_bytes;

tRouteReady = tCh;

stats = struct();
stats.helloTx = helloTx;
stats.tcTx = tcTx;
stats.protocolOverheadBytes = protocolOverheadBytes;
stats.airtimeOverheadSec = airtimeOverheadSec;

end

%% ============================================================
% Periodic OLSR overhead during a time interval T (seconds)
% Simplified count model: each node sends HELLO every helloInt,
% and TC every tcInt.
%% ============================================================
function stats = olsr_periodic_overhead(N, wifi, olsr, T)

% how many periodic messages per node during interval length T
nHelloPerNode = floor(T / olsr.helloInt);
nTCPerNode    = floor(T / olsr.tcInt);

helloTx = N * nHelloPerNode;
tcTx    = N * nTCPerNode;

helloFrameBytes = wifi.macHdrBytes + wifi.ipUdpBytes + olsr.HELLO_bytes;
tcFrameBytes    = wifi.macHdrBytes + wifi.ipUdpBytes + olsr.TC_bytes;

tHello = wifi_frame_service_time(helloFrameBytes, wifi, 'broadcast');
tTC    = wifi_frame_service_time(tcFrameBytes, wifi, 'broadcast');

airtimeOverheadSec = helloTx * tHello + tcTx * tTC;
protocolOverheadBytes = helloTx * olsr.HELLO_bytes + tcTx * olsr.TC_bytes;

stats = struct();
stats.helloTx = helloTx;
stats.tcTx = tcTx;
stats.protocolOverheadBytes = protocolOverheadBytes;
stats.airtimeOverheadSec = airtimeOverheadSec;

end

%% ============================================================
function stats = simulate_data_flow_shared_channel(flow, wifi, tStart)

path = flow.path;
H = numel(path)-1;
pktInterval = 1 / flow.dataRatePps;
pktsGenerated = floor(flow.Tsim * flow.dataRatePps);

tCh = tStart;
delays = zeros(pktsGenerated,1);

dataFrameBytes = wifi.macHdrBytes + wifi.ipUdpBytes + flow.payloadBytes;
airtimeDataSec = 0;

for p = 1:pktsGenerated
    tGen = tStart + (p-1)*pktInterval;
    tPkt = max(tGen, tCh);

    for h = 1:H
        tFrame = wifi_frame_service_time(dataFrameBytes, wifi, 'unicast');
        tPkt = tPkt + tFrame;
        airtimeDataSec = airtimeDataSec + tFrame;
    end

    tArr = tPkt;
    tCh = tArr;
    delays(p) = tArr - tGen;
end

stats = struct();
stats.pktsGenerated = pktsGenerated;
stats.pktsDelivered = pktsGenerated;
stats.PDR = 1.0;
stats.meanDelaySec = mean(delays);
stats.maxDelaySec = max(delays);
stats.airtimeDataSec = airtimeDataSec;

end