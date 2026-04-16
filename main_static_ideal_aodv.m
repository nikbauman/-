function out = main_static_ideal_aodv()
clc; %clear;
rng(1); % фиксируем для повторяемости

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

R = 180;                 % communication radius (m) (топология/соседи)
src = 1;                 % node index (1..N)

baseNode = 29;
srcDemo = 1;      % просто для вывода пути на графике
src = srcDemo;
dst = baseNode;

sources = setdiff(1:N, baseNode);   % ВСЕ, кто шлют телеметрию

Tsim = 10;               % seconds of DATA transmission (after route setup)
dataRatePps = 10;        % packets per second
payloadBytes = 512;      % application payload bytes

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
%  Deployment limits (constraints)
%% =======================
lim = struct();
lim.mtuIpBytes   = 1500;   % IP MTU assumption (no fragmentation modeled)
lim.alpha        = 0.8;    % effective link range factor (d <= alpha*R)
lim.dMinSafety   = 5;      % meters: minimal safety separation
lim.vMin         = 5;      % m/s
lim.vMax         = 15;     % m/s
lim.Tupd         = 1.0;    % s: topology/position update period
lim.Lmax         = 0.10;   % s: telemetry deadline (late = useless => drop)
lim.areaMargin   = 50;     % m: bounding box margin for "bounce"

% ---- MTU check (no fragmentation in model) ----
maxPayload = lim.mtuIpBytes - wifi.ipUdpBytes; % 1500-28 = 1472 for IPv4+UDP
if payloadBytes > maxPayload
    error('MTU constraint: payloadBytes=%d > maxPayload=%d (MTU=%d, no fragmentation modeled).', ...
        payloadBytes, maxPayload, lim.mtuIpBytes);
end

% ---- Safety distance check at t=0 ----
[minDist0, pair0] = min_pairwise_distance(pos);
if minDist0 < lim.dMinSafety
    error('Safety constraint: minDist=%.2f m < %.2f m between nodes %d and %d.', ...
        minDist0, lim.dMinSafety, pair0(1), pair0(2));
end

%% =======================
%  Topology with effective range
%% =======================
Reff = lim.alpha * R;           % effective reliable range
adj  = topology_from_coords(pos, Reff);

%% =======================
%  Find and print demo path (srcDemo -> base)
%% =======================
path = shortest_path_bfs(adj, src, dst);
if isempty(path)
    error('No path from src to dst with Reff=%.1f m (R=%.1f). Increase R/alpha or check coords.', Reff, R);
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

% AODV message sizes (protocol bytes only)
aodv = struct();
aodv.RREQ_bytes = 24;
aodv.RREP_bytes = 28;

%% =======================
%  EMC / Radio model (5 GHz + multi-channel + SINR)
%% =======================
radio = struct();

% 5 GHz channels (20 MHz)
radio.channels = [36 40 44 48];
radio.B = 20e6;           % Hz
radio.NF_dB = 10;         % noise figure
radio.Pt_dBm = 20;        % Tx power

% Path loss model (log-distance)
radio.d0 = 1;             % m
radio.PL0_dB = 46.4;      % ~FSPL at 1m around 5.18 GHz
radio.n = 2.4;            % path loss exponent

% Decoding threshold
radio.SINRth_dB = 6;     % threshold for successful decode

% Fast channel switch
radio.Tswitch = 1e-3;     % 1 ms switching latency

% External interference floor per channel (dBm) - baseline outside wall
radio.Ibg_dBm_by_ch = [-95 -92 -90 -94];  % same length as radio.channels

% "Noise wall" (spatial interference zone)
radio.wall = struct();
radio.wall.enabled = true;
radio.wall.xmin = 250; radio.wall.xmax = 420;
radio.wall.ymin = 160; radio.wall.ymax = 280;
% inside wall: extra interference per channel (dBm)
radio.wall.Iwall_dBm_by_ch = [-82 -80 -78 -81];

%% =======================
%  1) Route discovery (AODV) in time on a shared channel
%% =======================
tRouteReady = 0;
rdTotal = struct('rreqTx',0,'rrepTx',0,'protocolOverheadBytes',0,'airtimeOverheadSec',0);

for s = sources
    [tReady_s, st] = aodv_route_discovery_static_ideal(adj, s, baseNode, wifi, aodv);
    tRouteReady = tRouteReady + tReady_s;
    
    rdTotal.rreqTx = rdTotal.rreqTx + st.rreqTx;
    rdTotal.rrepTx = rdTotal.rrepTx + st.rrepTx;
    rdTotal.protocolOverheadBytes = rdTotal.protocolOverheadBytes + st.protocolOverheadBytes;
    rdTotal.airtimeOverheadSec = rdTotal.airtimeOverheadSec + st.airtimeOverheadSec;
end

rdStats = rdTotal;  % чтобы ниже твой отчёт не переписывать сильно

%% =======================
%  Interference model: background + other flows (simple Poisson)
%% =======================
tIntStart = tRouteReady;
tIntEnd   = tRouteReady + Tsim + 1;   % небольшой запас

% 1) background small frames (много мелкого трафика)
bg = struct();
bg.enabled = true;
bg.txNodes = setdiff(1:N, [src dst]);    % все кроме src/dst
bg.lambda = 20;                           % frames/sec per node
bg.frameBytes = wifi.macHdrBytes + wifi.ipUdpBytes + 200; % "мелкие" кадры

evBg = generate_poisson_tx_events(tIntStart, tIntEnd, bg.txNodes, bg.lambda, ...
    radio.channels, wifi, bg.frameBytes);

% 2) other flows as longer frames (как будто другие DATA-потоки)
of = struct();
of.enabled = true;
of.txNodes = bg.txNodes(1:min(8, numel(bg.txNodes))); % только 8 узлов
of.lambda = 5;                                        % frames/sec per node
of.frameBytes = wifi.macHdrBytes + wifi.ipUdpBytes + payloadBytes; % "длинные" кадры

evOf = generate_poisson_tx_events(tIntStart, tIntEnd, of.txNodes, of.lambda, ...
    radio.channels, wifi, of.frameBytes);

evInt = merge_events(evBg, evOf);

%% =======================
%  2) DATA flow simulation with EMC + fast channel switching
%% =======================
flow = struct();
flow.src = src;
flow.dst = dst;
flow.path = path;
flow.payloadBytes = payloadBytes;
flow.dataRatePps = dataRatePps;
flow.Tsim = Tsim;

dataStats = simulate_data_flow_emc_fast_switch(flow, wifi, radio, pos, evInt, tRouteReady);

%% =======================
%  Report
%% =======================
fprintf('\n=== STATIC + EMC (AODV) ===\n');
fprintf('N=%d, R=%.1f m, src=%d, dst=%d\n', N, R, src, dst);
fprintf('Shortest path hops: %d\n', numel(path)-1);

fprintf('\n-- Route discovery --\n');
fprintf('Route setup time: %.6f s\n', tRouteReady);
fprintf('RREQ tx count: %d, RREP tx count: %d\n', rdStats.rreqTx, rdStats.rrepTx);
fprintf('Protocol overhead bytes: %d\n', rdStats.protocolOverheadBytes);
fprintf('Airtime overhead: %.6f s\n', rdStats.airtimeOverheadSec);

fprintf('\n-- DATA flow (EMC) --\n');
fprintf('Packets generated: %d, delivered: %d, dropped: %d, PDR: %.3f\n', ...
    dataStats.pktsGenerated, dataStats.pktsDelivered, dataStats.pktsDropped, dataStats.PDR);
fprintf('Mean E2E delay (delivered): %.6f s, Max E2E delay (delivered): %.6f s\n', ...
    dataStats.meanDelaySec, dataStats.maxDelaySec);
fprintf('DATA airtime (our successful TX only): %.6f s\n', dataStats.airtimeDataSec);
fprintf('Switches (total): %d\n', dataStats.numSwitches);
fprintf('Channel usage (tx count per channel):\n');
for k=1:numel(radio.channels)
    fprintf('  ch %d : %d\n', radio.channels(k), dataStats.txCountPerChannel(k));
end
fprintf('Interference events: bg=%d, other=%d, total=%d\n', ...
    numel(evBg.t0), numel(evOf.t0), numel(evInt.t0));

fprintf('\n-- TOTAL (control + data) --\n');
fprintf('Total airtime: %.6f s\n', rdStats.airtimeOverheadSec + dataStats.airtimeDataSec);
fprintf('Total protocol overhead bytes (routing only): %d\n', rdStats.protocolOverheadBytes);

%% =======================
%  Visualization
%% =======================
limits = struct('lim',lim,'maxPayload',maxPayload,'payloadBytes',payloadBytes, ...
    'Reff',Reff,'minDist0',minDist0,'pair0',pair0);
visualize_topology_and_results(pos, adj, R, path, src, dst, radio, dataStats, limits);

    function [minD, pair] = min_pairwise_distance(pos)
        N = size(pos,1);
        minD = inf;
        pair = [1 1];
        for i=1:N
            for j=i+1:N
                d = norm(pos(i,:)-pos(j,:));
                if d < minD
                    minD = d;
                    pair = [i j];
                end
            end
        end
    end

    function ok = path_is_valid(path, adj)
        ok = true;
        for k = 1:(numel(path)-1)
            if ~adj(path(k), path(k+1))
                ok = false;
                return;
            end
        end
    end

    function [pos, vxy] = move_and_bounce(pos, vxy, dt, minXY, maxXY, baseNode)
        pos = pos + vxy*dt;
        pos(baseNode,:) = pos(baseNode,:) - vxy(baseNode,:)*dt; % база фиксируется
        
        for i=1:size(pos,1)
            if i == baseNode, continue; end
            
            if pos(i,1) < minXY(1), pos(i,1)=minXY(1); vxy(i,1)=-vxy(i,1); end
            if pos(i,1) > maxXY(1), pos(i,1)=maxXY(1); vxy(i,1)=-vxy(i,1); end
            if pos(i,2) < minXY(2), pos(i,2)=minXY(2); vxy(i,2)=-vxy(i,2); end
            if pos(i,2) > maxXY(2), pos(i,2)=maxXY(2); vxy(i,2)=-vxy(i,2); end
        end
    end

    function stats = simulate_swarm_telemetry_emc_fast_switch_aodv( ...
            sources, baseNode, wifi, radio, aodv, pos0, adj0, Reff, evInt, tStart, lim, ...
            dataRatePps, payloadBytes, Tsim)
        
        N = size(pos0,1);
        pos = pos0;
        
        % random velocities for all nodes except base
        rng(2); % separate seed for mobility
        speed = lim.vMin + (lim.vMax-lim.vMin)*rand(N,1);
        theta = 2*pi*rand(N,1);
        vxy = [speed.*cos(theta), speed.*sin(theta)];
        vxy(baseNode,:) = 0;
        
        % bounds for bouncing
        minXY = min(pos0,[],1) - lim.areaMargin;
        maxXY = max(pos0,[],1) + lim.areaMargin;
        
        % current adjacency with margin
        adj = adj0;
        
        % store per-source current path
        path = cell(N,1);
        
        % single-radio state: current channel per NODE (not per source)
        nodeChIdx = ones(N,1);
        
        for s = sources
            p = shortest_path_bfs(adj, s, baseNode);
            path{s} = p;
        end
        
        % build event list (all packets from all sources)
        pktsPerSrc = floor(Tsim * dataRatePps);
        nEv = numel(sources)*pktsPerSrc;
        events = zeros(nEv,2); % [tGen, src]
        idx = 1;
        for si = 1:numel(sources)
            s = sources(si);
            for k = 1:pktsPerSrc
                tGen = tStart + (k-1)/dataRatePps;
                events(idx,:) = [tGen, s];
                idx = idx + 1;
            end
        end
        events = sortrows(events,1);
        
        % packet/frame constants
        dataFrameBytes = wifi.macHdrBytes + wifi.ipUdpBytes + payloadBytes;
        tFrame = wifi_frame_service_time(dataFrameBytes, wifi, 'unicast');
        
        % global (shared) channel time for ALL our flows
        tCh = tStart;
        
        % mobility update scheduler
        tUpdNext = tStart + lim.Tupd;
        
        % stats
        pktsGenerated = size(events,1);
        pktsDelivered = 0;
        pktsDroppedPHY = 0;
        pktsDroppedLate = 0;
        numSwitches = 0;
        routeBreaks = 0;
        
        C = numel(radio.channels);
        txCountPerChannel = zeros(1,C);
        
        delaysDelivered = [];
        delayPerPacketSec = NaN(pktsGenerated,1);
        switchesPerPacket = zeros(pktsGenerated,1);
        
        % RD overhead during repairs
        rdRepair = struct('rreqTx',0,'rrepTx',0,'protocolOverheadBytes',0,'airtimeOverheadSec',0);
        
        for e = 1:pktsGenerated
            tGen = events(e,1);
            s = events(e,2);
            
            % when this packet can start contending
            tNow = max(tGen, tCh);
            
            % mobility updates up to tNow
            while tUpdNext <= tNow
                [pos, vxy] = move_and_bounce(pos, vxy, lim.Tupd, minXY, maxXY, baseNode);
                adj = topology_from_coords(pos, Reff);
                
                % route break check for this source
                if ~isempty(path{s}) && ~path_is_valid(path{s}, adj)
                    routeBreaks = routeBreaks + 1;
                    
                    % serialized RD repair on the shared channel
                    tCh = max(tCh, tUpdNext);
                    [tRD, st] = aodv_route_discovery_static_ideal(adj, s, baseNode, wifi, aodv);
                    tCh = tCh + tRD;
                    
                    rdRepair.rreqTx = rdRepair.rreqTx + st.rreqTx;
                    rdRepair.rrepTx = rdRepair.rrepTx + st.rrepTx;
                    rdRepair.protocolOverheadBytes = rdRepair.protocolOverheadBytes + st.protocolOverheadBytes;
                    rdRepair.airtimeOverheadSec = rdRepair.airtimeOverheadSec + st.airtimeOverheadSec;
                    
                    path{s} = shortest_path_bfs(adj, s, baseNode);
                end
                
                tUpdNext = tUpdNext + lim.Tupd;
            end
            
            % if no route -> drop (treated as PHY drop)
            if isempty(path{s}) || ~path_is_valid(path{s}, adj)
                pktsDroppedPHY = pktsDroppedPHY + 1;
                continue;
            end
            
            % deadline check before starting (queueing too long)
            if (tCh - tGen) > lim.Lmax
                pktsDroppedLate = pktsDroppedLate + 1;
                continue;
            end
            
            % serialize on shared channel
            tPkt = max(tGen, tCh);
            dropped = false;
            swThisPkt = 0;
            
            pth = path{s};
            H = numel(pth)-1;
            
            for h = 1:H
    tx = pth(h);
    rx = pth(h+1);

    % === per-hop channel choice ===
    % Если потребуется переключение, реальная передача начнётся после Tswitch,
    % поэтому оцениваем "лучший канал" в момент tPkt + Tswitch.
    tEval = tPkt + radio.Tswitch;
    chHop = choose_best_channel_idx(tx, rx, tEval, tFrame, radio, pos, evInt);

    % === enforce single-radio constraint (both ends must be tuned) ===
    needTx = (nodeChIdx(tx) ~= chHop);
    needRx = (nodeChIdx(rx) ~= chHop);

    if needTx || needRx
        % считаем переключения ПО УЗЛАМ
        numSwitches = numSwitches + double(needTx) + double(needRx);
        swThisPkt   = swThisPkt   + double(needTx) + double(needRx);

        % переключение (считаем, что tx и rx могут сделать его параллельно)
        tPkt = tPkt + radio.Tswitch;

        nodeChIdx(tx) = chHop;
        nodeChIdx(rx) = chHop;
    end

    % === attempt #1 ===
    ok1 = link_decode_success(tx, rx, chHop, tPkt, tPkt+tFrame, radio, pos, evInt);
    if ok1
        txCountPerChannel(chHop) = txCountPerChannel(chHop) + 1;
        tPkt = tPkt + tFrame;
        continue;
    end

    % === retry once: fast switch ===
    tPkt = tPkt + radio.Tswitch; % “быстро” переключились/переоценили канал

    chRetry = choose_best_channel_idx(tx, rx, tPkt, tFrame, radio, pos, evInt);

    needTx2 = (nodeChIdx(tx) ~= chRetry);
    needRx2 = (nodeChIdx(rx) ~= chRetry);
    if needTx2 || needRx2
        numSwitches = numSwitches + double(needTx2) + double(needRx2);
        swThisPkt   = swThisPkt   + double(needTx2) + double(needRx2);

        nodeChIdx(tx) = chRetry;
        nodeChIdx(rx) = chRetry;
    end

    ok2 = link_decode_success(tx, rx, chRetry, tPkt, tPkt+tFrame, radio, pos, evInt);
    if ok2
        txCountPerChannel(chRetry) = txCountPerChannel(chRetry) + 1;
        tPkt = tPkt + tFrame;
    else
        dropped = true;
        break;
    end
end
            
            switchesPerPacket(e) = swThisPkt;
            
            if dropped
                pktsDroppedPHY = pktsDroppedPHY + 1;
                tCh = tPkt;
                continue;
            end
            
            tArr = tPkt;
            tCh = tArr;
            
            d = tArr - tGen;
            if d <= lim.Lmax
                pktsDelivered = pktsDelivered + 1;
                delaysDelivered(end+1,1) = d; %#ok<AGROW>
                delayPerPacketSec(e) = d;
            else
                pktsDroppedLate = pktsDroppedLate + 1;
            end
        end
        
        PDR = pktsDelivered / pktsGenerated;
        
        if isempty(delaysDelivered)
            meanDelaySec = NaN;
            maxDelaySec = NaN;
        else
            meanDelaySec = mean(delaysDelivered);
            maxDelaySec  = max(delaysDelivered);
        end
        
        % airtime of OUR successful transmissions only (как у тебя)
        airtimeDataSec = sum(txCountPerChannel) * tFrame;
        
        stats = struct();
        stats.pktsGenerated = pktsGenerated;
        stats.pktsDelivered = pktsDelivered;
        stats.pktsDropped = pktsDroppedPHY + pktsDroppedLate;
        stats.pktsDroppedPHY = pktsDroppedPHY;
        stats.pktsDroppedLate = pktsDroppedLate;
        stats.PDR = PDR;
        
        stats.meanDelaySec = meanDelaySec;
        stats.maxDelaySec  = maxDelaySec;
        stats.airtimeDataSec = airtimeDataSec;
        
        stats.numSwitches = numSwitches;
        stats.txCountPerChannel = txCountPerChannel;
        
        stats.delayPerPacketSec = delayPerPacketSec;
        stats.switchesPerPacket = switchesPerPacket;
        
        stats.routeBreaks = routeBreaks;
        stats.rdRepair = rdRepair;
    end

%% =======================
%  return metrics for comparison/export
%% =======================
out = struct();
out.routeSetupTimeSec = tRouteReady;
out.rreqTx = rdStats.rreqTx;
out.rrepTx = rdStats.rrepTx;

out.routingOverheadBytes = rdStats.protocolOverheadBytes;
out.routingAirtimeOverheadSec = rdStats.airtimeOverheadSec;

out.pktsGenerated = dataStats.pktsGenerated;
out.pktsDelivered = dataStats.pktsDelivered;
out.pktsDropped   = dataStats.pktsDropped;
out.pdr = dataStats.PDR;

out.meanE2EDelaySec = dataStats.meanDelaySec;
out.maxE2EDelaySec  = dataStats.maxDelaySec;

out.dataAirtimeSec  = dataStats.airtimeDataSec;
out.totalAirtimeSec = rdStats.airtimeOverheadSec + dataStats.airtimeDataSec;

out.numSwitches = dataStats.numSwitches;
out.txCountPerChannel = dataStats.txCountPerChannel;
out.delayPerPacketSec = dataStats.delayPerPacketSec;
out.switchesPerPacket = dataStats.switchesPerPacket;
out.channels = radio.channels;

out.lim = lim;
out.Reff = Reff;
out.maxPayload = maxPayload;
out.minDist0 = minDist0;
out.minDistPair0 = pair0;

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
function [tRouteReady, stats] = aodv_route_discovery_static_ideal(adj, src, dst, wifi, aodv)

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

rreqFrameBytes = wifi.macHdrBytes + wifi.ipUdpBytes + aodv.RREQ_bytes;

% source RREQ
protocolOverheadBytes = protocolOverheadBytes + aodv.RREQ_bytes;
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
        protocolOverheadBytes = protocolOverheadBytes + aodv.RREQ_bytes;
        tFrame = wifi_frame_service_time(rreqFrameBytes, wifi, 'broadcast');
        tCh = tCh + tFrame;
        airtimeOverheadSec = airtimeOverheadSec + tFrame;
        rreqTx = rreqTx + 1;
    end
    
    frontier = unique(nextFrontier);
end

% reverse path for RREP
revPath = dst;
u = dst;
while u ~= src
    u = parent(u);
    if u == 0, error('Parent chain broken.'); end
    revPath(end+1) = u; %#ok<AGROW>
end
revPath = revPath(:).'; % dst ... src

% -------- RREP unicast back --------
rrepTx = 0;
rrepFrameBytes = wifi.macHdrBytes + wifi.ipUdpBytes + aodv.RREP_bytes;

for i = 1:(numel(revPath)-1)
    protocolOverheadBytes = protocolOverheadBytes + aodv.RREP_bytes;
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
function stats = simulate_data_flow_emc_fast_switch(flow, wifi, radio, pos, evInt, tStart)
% DATA with EMC (per-hop channel selection) + single-radio constraint:
% - each hop may use different channel (choose best before EVERY hop)
% - each node can be tuned to only one channel at a time (nodeChIdx)
% - switching costs radio.Tswitch (tx/rx retune assumed concurrent)
% - if attempt#1 fails -> fast switch + retry once

path = flow.path;
H = numel(path)-1;

pktInterval   = 1 / flow.dataRatePps;
pktsGenerated = floor(flow.Tsim * flow.dataRatePps);

dataFrameBytes = wifi.macHdrBytes + wifi.ipUdpBytes + flow.payloadBytes;
tFrame = wifi_frame_service_time(dataFrameBytes, wifi, 'unicast');

tCh = tStart; % our own flow serialization (single flow)

% --- single-radio state: current channel per NODE (not per flow) ---
N = size(pos,1);
nodeChIdx = ones(N,1); % start tuned to channel index 1 for everyone

delaysDelivered    = [];
delayPerPacketSec  = NaN(pktsGenerated,1);
switchesPerPacket  = zeros(pktsGenerated,1);

pktsDelivered = 0;
pktsDropped   = 0;
numSwitches   = 0;

C = numel(radio.channels);
txCountPerChannel = zeros(1, C);

for p = 1:pktsGenerated
    tGen = tStart + (p-1)*pktInterval;
    tPkt = max(tGen, tCh);
    
    dropped   = false;
    swThisPkt = 0;
    
    for h = 1:H
        tx = path(h);
        rx = path(h+1);
        
        % -----------------------------
        % Choose best channel FOR THIS HOP (per-hop different channels)
        % -----------------------------
        ch1 = choose_best_channel_idx(tx, rx, tPkt, tFrame, radio, pos, evInt);
        if isempty(ch1) || isnan(ch1) || ch1 < 1
            dropped = true;
            break;
        end
        
        % -----------------------------
        % Enforce single-radio constraint:
        % BOTH tx and rx must be on ch1 before attempt#1
        % (switch assumed concurrent -> pay Tswitch once if any needs retune)
        % -----------------------------
        needTx = (nodeChIdx(tx) ~= ch1);
        needRx = (nodeChIdx(rx) ~= ch1);
        if needTx || needRx
            % count switches per node (for stats)
            numSwitches = numSwitches + double(needTx) + double(needRx);
            swThisPkt   = swThisPkt   + double(needTx) + double(needRx);
            
            % retune (concurrent)
            tPkt = tPkt + radio.Tswitch;
            
            nodeChIdx(tx) = ch1;
            nodeChIdx(rx) = ch1;
        end
        
        % ---- attempt 1 on ch1 ----
        ok1 = link_decode_success(tx, rx, ch1, tPkt, tPkt+tFrame, radio, pos, evInt);
        if ok1
            txCountPerChannel(ch1) = txCountPerChannel(ch1) + 1;
            tPkt = tPkt + tFrame;
            continue;
        end
        
        % -----------------------------
        % Fast switch + retry once
        % -----------------------------
        tPkt = tPkt + radio.Tswitch; % time spent to switch/re-evaluate channel
        
        ch2 = choose_best_channel_idx(tx, rx, tPkt, tFrame, radio, pos, evInt);
        if isempty(ch2) || isnan(ch2) || ch2 < 1
            dropped = true;
            break;
        end
        
        % retune both nodes to ch2 if needed (no extra time: already paid Tswitch above)
        needTx2 = (nodeChIdx(tx) ~= ch2);
        needRx2 = (nodeChIdx(rx) ~= ch2);
        if needTx2 || needRx2
            numSwitches = numSwitches + double(needTx2) + double(needRx2);
            swThisPkt   = swThisPkt   + double(needTx2) + double(needRx2);
            
            nodeChIdx(tx) = ch2;
            nodeChIdx(rx) = ch2;
        end
        
        ok2 = link_decode_success(tx, rx, ch2, tPkt, tPkt+tFrame, radio, pos, evInt);
        if ok2
            txCountPerChannel(ch2) = txCountPerChannel(ch2) + 1;
            tPkt = tPkt + tFrame;
        else
            dropped = true;
            break;
        end
    end
    
    switchesPerPacket(p) = swThisPkt;
    
    if dropped
        pktsDropped = pktsDropped + 1;
        tCh = tPkt; % serialize after this attempt
    else
        pktsDelivered = pktsDelivered + 1;
        tArr = tPkt;
        tCh = tArr;
        
        d = tArr - tGen;
        delaysDelivered(end+1,1) = d; %#ok<AGROW>
        delayPerPacketSec(p) = d;
    end
end

PDR = pktsDelivered / pktsGenerated;

if isempty(delaysDelivered)
    meanDelaySec = NaN;
    maxDelaySec  = NaN;
else
    meanDelaySec = mean(delaysDelivered);
    maxDelaySec  = max(delaysDelivered);
end

% Airtime: count only OUR successful transmissions airtime (simplified)
airtimeDataSec = sum(txCountPerChannel) * tFrame;

stats = struct();
stats.pktsGenerated = pktsGenerated;
stats.pktsDelivered = pktsDelivered;
stats.pktsDropped   = pktsDropped;
stats.PDR           = PDR;

stats.meanDelaySec   = meanDelaySec;
stats.maxDelaySec    = maxDelaySec;
stats.airtimeDataSec = airtimeDataSec;

stats.numSwitches       = numSwitches;
stats.txCountPerChannel = txCountPerChannel;

stats.delayPerPacketSec = delayPerPacketSec;
stats.switchesPerPacket = switchesPerPacket;
end

%% ===================== EMC helper functions =====================

function ev = merge_events(a, b)
ev = struct();
ev.t0 = [a.t0; b.t0];
ev.t1 = [a.t1; b.t1];
ev.tx = [a.tx; b.tx];
ev.chIdx = [a.chIdx; b.chIdx];
end

function ev = generate_poisson_tx_events(tStart, tEnd, txNodes, lambda, channels, wifi, frameBytes)
% Poisson transmissions per node, random channel uniform
% inter-arrival = -log(U)/lambda (no toolboxes)

tFrame = wifi_frame_service_time(frameBytes, wifi, 'unicast');
C = numel(channels);

t0 = [];
t1 = [];
tx = [];
chIdx = [];

for n = 1:numel(txNodes)
    node = txNodes(n);
    t = tStart;
    
    while true
        u = rand();
        dt = -log(max(u, 1e-12)) / lambda;
        t = t + dt;
        if t > tEnd, break; end
        
        ci = randi(C);
        
        t0(end+1,1) = t; %#ok<AGROW>
        t1(end+1,1) = t + tFrame; %#ok<AGROW>
        tx(end+1,1) = node; %#ok<AGROW>
        chIdx(end+1,1) = ci; %#ok<AGROW>
    end
end

ev = struct();
ev.t0 = t0;
ev.t1 = t1;
ev.tx = tx;
ev.chIdx = chIdx;
end

function ok = link_decode_success(tx, rx, chIdx, t0, t1, radio, pos, evInt)
sinr_dB = sinr_link_dB(tx, rx, chIdx, t0, t1, radio, pos, evInt);
ok = (sinr_dB >= radio.SINRth_dB);
end

function bestIdx = choose_best_channel_idx(tx, rx, t0, tFrame, radio, pos, evInt)
C = numel(radio.channels);
bestIdx = 1;
bestSINR = -Inf;

for ci = 1:C
    s = sinr_link_dB(tx, rx, ci, t0, t0+tFrame, radio, pos, evInt);
    if s > bestSINR
        bestSINR = s;
        bestIdx = ci;
    end
end
end

function sinr_dB = sinr_link_dB(tx, rx, chIdx, t0, t1, radio, pos, evInt)
% desired signal power at rx
PrSig_dBm = rx_power_dBm_logdist(pos(tx,:), pos(rx,:), radio);

% noise
N_dBm = noise_power_dBm(radio.B, radio.NF_dB);

% external interference (background / noise wall)
Iext_dBm = external_interference_dBm(pos(rx,:), chIdx, radio);

% interference from overlapping transmissions on same channel
I_mW = 10^(Iext_dBm/10);

idx = (evInt.chIdx == chIdx) & (evInt.t0 < t1) & (evInt.t1 > t0);
if any(idx)
    txk = evInt.tx(idx);
    for k = 1:numel(txk)
        PrInt_dBm = rx_power_dBm_logdist(pos(txk(k),:), pos(rx,:), radio);
        I_mW = I_mW + 10^(PrInt_dBm/10);
    end
end

PrSig_mW = 10^(PrSig_dBm/10);
N_mW = 10^(N_dBm/10);

sinr_dB = 10*log10(PrSig_mW / (N_mW + I_mW));
end

function Pr_dBm = rx_power_dBm_logdist(txPos, rxPos, radio)
d = norm(txPos - rxPos);
d = max(d, radio.d0);
PL_dB = radio.PL0_dB + 10*radio.n*log10(d/radio.d0);
Pr_dBm = radio.Pt_dBm - PL_dB;
end

function N_dBm = noise_power_dBm(B, NF_dB)
% Thermal noise density: -174 dBm/Hz
N_dBm = -174 + 10*log10(B) + NF_dB;
end

function I_dBm = external_interference_dBm(rxPos, chIdx, radio)
Ibg = radio.Ibg_dBm_by_ch(chIdx);

if isfield(radio, 'wall') && radio.wall.enabled
    if rxPos(1) >= radio.wall.xmin && rxPos(1) <= radio.wall.xmax && ...
            rxPos(2) >= radio.wall.ymin && rxPos(2) <= radio.wall.ymax
        I_dBm = radio.wall.Iwall_dBm_by_ch(chIdx);
        return;
    end
end

I_dBm = Ibg;
end

%% ===================== Visualization =====================

function visualize_topology_and_results(pos, adj, R, path, src, dst, radio, dataStats, limits)
% --- unpack limits passed from main ---
lim        = limits.lim;
maxPayload = limits.maxPayload;
payloadBytes = limits.payloadBytes;
Reff       = limits.Reff;
minDist0   = limits.minDist0;
pair0      = limits.pair0;
% -------- Figure 1: topology + adjacency + path + wall
figure('Name','Topology + Path + Noise Wall','Color','w'); hold on; grid on;

% edges (adjacency)
N = size(pos,1);
for i=1:N
    for j=i+1:N
        if adj(i,j)
            plot([pos(i,1) pos(j,1)], [pos(i,2) pos(j,2)], '-', ...
                'Color', [0.85 0.85 0.85], 'LineWidth', 0.5);
        end
    end
end

% noise wall
if isfield(radio,'wall') && radio.wall.enabled
    x = radio.wall.xmin; y = radio.wall.ymin;
    w = radio.wall.xmax - radio.wall.xmin;
    h = radio.wall.ymax - radio.wall.ymin;
    rectangle('Position',[x y w h], 'EdgeColor',[0.8 0.2 0.2], 'LineWidth',1.5, ...
        'LineStyle','--');
    text(x, y+h+8, 'Noise wall', 'Color',[0.8 0.2 0.2], 'FontWeight','bold');
end

% nodes
scatter(pos(:,1), pos(:,2), 36, 'k', 'filled');

% labels (можно выключить, если мешает)
for i=1:N
    text(pos(i,1)+4, pos(i,2)+4, sprintf('%d',i), 'FontSize',8, 'Color',[0.1 0.1 0.1]);
end

% highlight src/dst
scatter(pos(src,1), pos(src,2), 90, [0 0.6 0], 'filled');
scatter(pos(dst,1), pos(dst,2), 90, [0.7 0 0.7], 'filled');

% path edges
for k=1:numel(path)-1
    u = path(k); v = path(k+1);
    plot([pos(u,1) pos(v,1)], [pos(u,2) pos(v,2)], '-', 'Color',[0 0.4 1], 'LineWidth', 2.5);
end

title(sprintf('Adjacency (R=%.0f m) + route path', R));
xlabel('x (m)'); ylabel('y (m)');
axis equal;

% -------- Figure 2: delay per packet (NaN for drops)
figure('Name','E2E Delay per Packet','Color','w'); grid on; hold on;
plot(dataStats.delayPerPacketSec, '-o', 'LineWidth', 1.2, 'MarkerSize', 4);
xlabel('Packet index');
ylabel('E2E delay (s)');
title('E2E delay per packet (NaN = dropped)');

% -------- Figure 3: channel usage
figure('Name','Channel usage','Color','w'); grid on;
bar(radio.channels, dataStats.txCountPerChannel);
xlabel('5 GHz channel number');
ylabel('Successful unicast TX count (our flow)');
title('Channel usage (successful transmissions)');

% -------- Figure 4: switches per packet
figure('Name','Switches per packet','Color','w'); grid on; hold on;
stem(dataStats.switchesPerPacket, 'LineWidth', 1.2);
xlabel('Packet index');
ylabel('Switch count');
title('Fast-switch events per packet');


lim = limits.lim;
maxPayload  = limits.maxPayload;
payloadBytes = limits.payloadBytes;
Reff = limits.Reff;
minDist0 = limits.minDist0;
pair0 = limits.pair0;
fprintf('\n-- LIMITS (deployment constraints) --\n');
fprintf('MTU=%d => maxPayload=%d B, payload=%d B\n', lim.mtuIpBytes, maxPayload, payloadBytes);
fprintf('alpha=%.2f => Reff=%.1f m (instead of R=%.1f m)\n', lim.alpha, Reff, R);
fprintf('dMinSafety=%.1f m, minDist(t0)=%.2f m (nodes %d-%d)\n', ...
    lim.dMinSafety, minDist0, pair0(1), pair0(2));
fprintf('mobility: v~U[%.1f,%.1f] m/s, Tupd=%.2f s, deadline Lmax=%.3f s\n', ...
    lim.vMin, lim.vMax, lim.Tupd, lim.Lmax);
end

