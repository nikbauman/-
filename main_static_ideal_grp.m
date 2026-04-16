function out = main_static_ideal_grp()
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
src = 1;                 % node index (1..N)
dst = 29;

Tsim = 10;               % seconds of DATA transmission
dataRatePps = 10;        % packets per second
payloadBytes = 512;      % application payload bytes

adj = topology_from_coords(pos, R);

%% =======================
%  Build GRP greedy path (static + ideal)
%% =======================
[path, ok] = grp_greedy_path(adj, pos, src, dst);
if ~ok
    fprintf('GRP greedy forwarding FAILED: no progress neighbor at some hop.\n');
    fprintf('PDR will be 0 in this simplified STATIC+IDEAL GRP.\n');
end

if ok
    fprintf('Path nodes: ');
    fprintf('%d ', path);
    fprintf('\n');
    fprintf('Path hop count: %d\n', numel(path)-1);
    for i=1:(numel(path)-1)
        u = path(i); v = path(i+1);
        d = norm(pos(u,:)-pos(v,:));
        fprintf('hop %d: %d -> %d  dist=%.2f m\n', i, u, v, d);
    end
end

%% =======================
%  Wi-Fi airtime model (simplified)
%% =======================
wifi = struct();
wifi.Rb = 54e6;                 % bits/s
wifi.slot = 9e-6;               % slot time
wifi.SIFS = 16e-6;
wifi.DIFS = 34e-6;
wifi.CWmin = 15;
wifi.preamble = 20e-6;          % simplified preamble+PLCP
wifi.macHdrBytes = 34;          % rough MAC hdr+FCS
wifi.ackBytes = 14;             % rough ACK size
wifi.ipUdpBytes = 28;           % IPv4+UDP

%% =======================
%  GRP header (inside DATA)  <-- THIS is analogous to Bsr in DSR
%% =======================
grp = struct();
grp.BgeoBytes = 16;  % фиксированный geo-header (dst position + fields), simplified

%% =======================
%  1) Route "setup" (GRP has no discovery in ideal model)
%% =======================
tRouteReady = 0.0;
rdStats = struct();
rdStats.rreqTx = 0;
rdStats.rrepTx = 0;
rdStats.protocolOverheadBytes = 0;
rdStats.airtimeOverheadSec = 0;

%% =======================
%  2) DATA flow simulation on a shared channel
%% =======================
flow = struct();
flow.src = src;
flow.dst = dst;
flow.path = path;                 % can be empty if ok=false
flow.payloadBytes = payloadBytes;
flow.dataRatePps = dataRatePps;
flow.Tsim = Tsim;
flow.BgeoBytes = grp.BgeoBytes;
flow.okPath = ok;

dataStats = simulate_data_flow_shared_channel_grp(flow, wifi, tRouteReady);

%% =======================
%  Report
%% =======================
fprintf('\n=== STATIC + IDEAL (GRP) ===\n');
fprintf('N=%d, R=%.1f m, src=%d, dst=%d\n', N, R, src, dst);

if ok
    fprintf('Greedy path hops: %d\n', numel(path)-1);
else
    fprintf('Greedy path hops: N/A (failed)\n');
end

fprintf('\n-- Route discovery --\n');
fprintf('Route setup time: %.6f s\n', tRouteReady);
fprintf('RREQ tx count: %d, RREP tx count: %d\n', rdStats.rreqTx, rdStats.rrepTx);
fprintf('Protocol overhead bytes: %d\n', rdStats.protocolOverheadBytes);
fprintf('Airtime overhead: %.6f s\n', rdStats.airtimeOverheadSec);

fprintf('\n-- DATA flow --\n');
fprintf('Packets generated: %d, delivered: %d, PDR: %.3f\n', ...
    dataStats.pktsGenerated, dataStats.pktsDelivered, dataStats.PDR);
fprintf('Mean E2E delay: %.6f s, Max E2E delay: %.6f s\n', ...
    dataStats.meanDelaySec, dataStats.maxDelaySec);
fprintf('DATA airtime: %.6f s\n', dataStats.airtimeDataSec);

fprintf('\n-- TOTAL (control + data) --\n');
fprintf('Total airtime: %.6f s\n', rdStats.airtimeOverheadSec + dataStats.airtimeDataSec);
fprintf('Total protocol overhead bytes (routing only): %d\n', rdStats.protocolOverheadBytes);

% ===== return metrics for comparison/export =====
out = struct();

% --- basic ---
out.routeSetupTimeSec = tRouteReady;
out.rreqTx = rdStats.rreqTx;
out.rrepTx = rdStats.rrepTx;

out.pktsGenerated = dataStats.pktsGenerated;
out.pktsDelivered = dataStats.pktsDelivered;
out.pdr = dataStats.PDR;

out.meanE2EDelaySec = dataStats.meanDelaySec;
out.maxE2EDelaySec  = dataStats.maxDelaySec;

out.dataAirtimeSec  = dataStats.airtimeDataSec;
out.totalAirtimeSec = rdStats.airtimeOverheadSec + dataStats.airtimeDataSec;

% --- control overhead (в GRP = 0 в твоей модели) ---
out.routingOverheadBytes_control = rdStats.protocolOverheadBytes;
out.routingAirtimeOverheadSec_control = rdStats.airtimeOverheadSec;

% --- DATA-header overhead (geo-header внутри DATA) ---
if ok
    H = numel(path) - 1;     % hops
else
    H = 0;
end

txCountData = out.pktsDelivered * H;   % сколько unicast-передач DATA по эфиру (по хопам)

% Байты geo-header "по эфиру" (на каждом хопе он снова передаётся)
out.routingOverheadBytes_dataHdr = txCountData * grp.BgeoBytes;

% Airtime overhead именно из-за geo-header:
% считаем разницу времени unicast-кадра с geo-header и без него
bytesNoHdr  = wifi.macHdrBytes + wifi.ipUdpBytes + payloadBytes;
bytesWithHdr = bytesNoHdr + grp.BgeoBytes;

tNoHdr  = wifi_frame_service_time(bytesNoHdr,  wifi, 'unicast');
tWithHdr = wifi_frame_service_time(bytesWithHdr, wifi, 'unicast');

out.routingAirtimeOverheadSec_dataHdr = txCountData * (tWithHdr - tNoHdr);

% --- totals for "routing overhead" (control + header-in-data) ---
out.routingOverheadBytes_total = out.routingOverheadBytes_control + out.routingOverheadBytes_dataHdr;
out.routingAirtimeOverheadSec_total = out.routingAirtimeOverheadSec_control + out.routingAirtimeOverheadSec_dataHdr;

% --- compatibility fields (если ты уже их используешь в общей таблице) ---
% ВНИМАНИЕ: эти значения НЕ надо складывать с dataAirtimeSec, иначе будет double count,
% потому что dataAirtimeSec уже включает geo-header.
% --- unified fields for comparison (use TOTAL overhead) ---
out.routingOverheadBytes = out.routingOverheadBytes_total;
out.routingAirtimeOverheadSec = out.routingAirtimeOverheadSec_total;
out.totalRoutingOverheadBytes = out.routingOverheadBytes_total;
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
function [path, ok] = grp_greedy_path(adj, pos, src, dst)
% Greedy forwarding:
% choose neighbor that is strictly closer to dst than current node
% (prevents loops in static case)

if src == dst
    path = src; ok = true; return;
end

N = size(adj,1);
path = src;
cur = src;
visited = false(N,1);
visited(cur) = true;

ok = true;
maxSteps = N + 5;

for step = 1:maxSteps
    nbrs = find(adj(cur,:));
    if isempty(nbrs)
        ok = false; path = []; return;
    end

    dCur = norm(pos(cur,:) - pos(dst,:));
    bestV = -1;
    bestD = inf;

    for v = nbrs
        dV = norm(pos(v,:) - pos(dst,:));
        if dV < dCur - 1e-12 % strict progress
            if dV < bestD
                bestD = dV;
                bestV = v;
            end
        end
    end

    if bestV < 0
        ok = false; path = []; return;
    end

    cur = bestV;
    path(end+1) = cur; %#ok<AGROW>

    if cur == dst
        return;
    end

    if visited(cur)
        ok = false; path = []; return;
    end
    visited(cur) = true;
end

ok = false;
path = [];
end

%% ============================================================
function stats = simulate_data_flow_shared_channel_grp(flow, wifi, tStart)
% DATA includes GRP geo-header BgeoBytes in frame size

pktsGenerated = floor(flow.Tsim * flow.dataRatePps);

if ~flow.okPath
    stats = struct();
    stats.pktsGenerated = pktsGenerated;
    stats.pktsDelivered = 0;
    stats.PDR = 0.0;
    stats.meanDelaySec = inf;
    stats.maxDelaySec = inf;
    stats.airtimeDataSec = 0.0;
    return;
end

path = flow.path;
H = numel(path)-1;
pktInterval = 1 / flow.dataRatePps;

tCh = tStart;
delays = zeros(pktsGenerated,1);

dataFrameBytes = wifi.macHdrBytes + wifi.ipUdpBytes + flow.payloadBytes + flow.BgeoBytes;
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