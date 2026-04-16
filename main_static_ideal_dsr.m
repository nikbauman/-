function out = main_static_ideal_dsr()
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

Tsim = 10;               % seconds of DATA transmission (after route setup)
dataRatePps = 10;        % packets per second
payloadBytes = 512;      % application payload bytes

adj = topology_from_coords(pos, R);

% Find and print path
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
wifi.Rb = 54e6;                 % bits/s (simplified PHY rate)
wifi.slot = 9e-6;               % slot time
wifi.SIFS = 16e-6;
wifi.DIFS = 34e-6;
wifi.CWmin = 15;
wifi.preamble = 20e-6;          % simplified preamble+PLCP
wifi.macHdrBytes = 34;          % rough MAC hdr+FCS
wifi.ackBytes = 14;             % rough ACK size
wifi.ipUdpBytes = 28;           % IPv4+UDP

%% =======================
%  DSR message/header sizes (simplified, but key effect is captured)
%  IMPORTANT: Bsr is included in DATA airtime and delay.
%% =======================
dsr = struct();
dsr.addrBytes = 4;      % bytes per address in source route / route record list
dsr.RREQ_base = 16;     % base bytes for DSR RREQ (without route record list)
dsr.RREP_base = 16;     % base bytes for DSR RREP (without route list)
dsr.SR_base   = 8;      % base bytes for source route option inside DATA

%% =======================
%  1) Route discovery (DSR) in time on a shared channel
%% =======================
[tRouteReady, rdStats] = dsr_route_discovery_static_ideal(adj, src, dst, wifi, dsr);

%% =======================
%  2) DATA flow simulation on a shared channel (after route ready)
%     DATA includes DSR source-route header Bsr
%% =======================
flow = struct();
flow.src = src;
flow.dst = dst;
flow.path = path;
flow.payloadBytes = payloadBytes;
flow.dataRatePps = dataRatePps;
flow.Tsim = Tsim;

H = numel(path) - 1;
nodesInRoute = H + 1;
flow.BsrBytes = dsr.SR_base + dsr.addrBytes * nodesInRoute;  % <-- Bsr

dataStats = simulate_data_flow_shared_channel_dsr(flow, wifi, tRouteReady);

%% =======================
%  Report
%% =======================
fprintf('\n=== STATIC + IDEAL (DSR) ===\n');
fprintf('N=%d, R=%.1f m, src=%d, dst=%d\n', N, R, src, dst);
fprintf('Shortest path hops: %d\n', numel(path)-1);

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
out.routeSetupTimeSec = tRouteReady;

out.rreqTx = rdStats.rreqTx;
out.rrepTx = rdStats.rrepTx;

out.routingOverheadBytes = rdStats.protocolOverheadBytes;
out.routingAirtimeOverheadSec = rdStats.airtimeOverheadSec;

out.pktsGenerated = dataStats.pktsGenerated;
out.pktsDelivered = dataStats.pktsDelivered;
out.pdr = dataStats.PDR;

out.meanE2EDelaySec = dataStats.meanDelaySec;
out.maxE2EDelaySec  = dataStats.maxDelaySec;

out.dataAirtimeSec  = dataStats.airtimeDataSec;

out.totalAirtimeSec = rdStats.airtimeOverheadSec + dataStats.airtimeDataSec;
out.totalRoutingOverheadBytes = rdStats.protocolOverheadBytes;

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
function [tRouteReady, stats] = dsr_route_discovery_static_ideal(adj, src, dst, wifi, dsr)
% DSR Route Discovery (static + ideal):
% - RREQ flood with duplicate suppression
% - RREQ size grows with route record length (depends on distance from src)
% - RREP unicast back along reverse path, carries full source route

N = size(adj,1);
protocolOverheadBytes = 0;
airtimeOverheadSec = 0;
tCh = 0;

% -------- RREQ flood --------
visited = false(N,1);
parent = zeros(N,1);
dist = inf(N,1);

visited(src)=true;
dist(src)=0;
frontier = src;
rreqTx = 0;

% RREQ protocol bytes as function of transmitter hop distance d from src:
% route record has (d+1) addresses: [src .. current]
rreq_proto_bytes = @(d) (dsr.RREQ_base + dsr.addrBytes * (d + 1));

% source RREQ
protoB = rreq_proto_bytes(0);
protocolOverheadBytes = protocolOverheadBytes + protoB;
rreqFrameBytes = wifi.macHdrBytes + wifi.ipUdpBytes + protoB;
tFrame = wifi_frame_service_time(rreqFrameBytes, wifi, 'broadcast');
tCh = tCh + tFrame;
airtimeOverheadSec = airtimeOverheadSec + tFrame;
rreqTx = rreqTx + 1;

found = (src==dst);

while ~found
    nextFrontier = [];
    for u = frontier
        nbrs = find(adj(u,:));
        for v = nbrs
            if ~visited(v)
                visited(v)=true;
                parent(v)=u;
                dist(v)=dist(u)+1;
                nextFrontier(end+1) = v; %#ok<AGROW>
                if v==dst
                    found = true;
                end
            end
        end
    end

    if isempty(nextFrontier)
        error('RREQ flood failed: dst not reachable.');
    end

    % rebroadcast by new nodes (except dst)
    for k = 1:numel(nextFrontier)
        v = nextFrontier(k);
        if v == dst, continue; end

        protoB = rreq_proto_bytes(dist(v));
        protocolOverheadBytes = protocolOverheadBytes + protoB;

        rreqFrameBytes = wifi.macHdrBytes + wifi.ipUdpBytes + protoB;
        tFrame = wifi_frame_service_time(rreqFrameBytes, wifi, 'broadcast');
        tCh = tCh + tFrame;
        airtimeOverheadSec = airtimeOverheadSec + tFrame;
        rreqTx = rreqTx + 1;
    end

    frontier = unique(nextFrontier);
end

% reverse path for RREP (dst ... src)
revPath = dst;
u = dst;
while u ~= src
    u = parent(u);
    if u == 0, error('Parent chain broken.'); end
    revPath(end+1) = u; %#ok<AGROW>
end
revPath = revPath(:).';

% -------- RREP unicast back --------
hopCount = numel(revPath) - 1;
nodesInRoute = hopCount + 1;
rrepProtoBytes = dsr.RREP_base + dsr.addrBytes * nodesInRoute;

rrepTx = 0;
rrepFrameBytes = wifi.macHdrBytes + wifi.ipUdpBytes + rrepProtoBytes;

for i = 1:(numel(revPath)-1)
    protocolOverheadBytes = protocolOverheadBytes + rrepProtoBytes;
    tFrame = wifi_frame_service_time(rrepFrameBytes, wifi, 'unicast');
    tCh = tCh + tFrame;
    airtimeOverheadSec = airtimeOverheadSec + tFrame;
    rrepTx = rrepTx + 1;
end

tRouteReady = tCh;

stats = struct();
stats.rreqTx = rreqTx;
stats.rrepTx = rrepTx;
stats.protocolOverheadBytes = protocolOverheadBytes;
stats.airtimeOverheadSec = airtimeOverheadSec;

end

%% ============================================================
function stats = simulate_data_flow_shared_channel_dsr(flow, wifi, tStart)
% Same as AODV data flow, but DATA includes DSR source-route header BsrBytes

path = flow.path;
H = numel(path)-1;
pktInterval = 1 / flow.dataRatePps;
pktsGenerated = floor(flow.Tsim * flow.dataRatePps);

tCh = tStart;
delays = zeros(pktsGenerated,1);

dataFrameBytes = wifi.macHdrBytes + wifi.ipUdpBytes + flow.payloadBytes + flow.BsrBytes;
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