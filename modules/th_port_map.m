function map = th_port_map(cfg, seed)
% TH_PORT_MAP  港口集装箱堆场栅格地图（布局对齐图 2-3，尺度对齐洋山四期）
%
% 四条带（自上而下 = 自岸侧向内陆）：① 前沿作业区（岸桥下 AGV 交接带，S 站点）
%   ② 水平运输区（AGV 主通道网）③ 缓冲交接区（交接位，D 站点）④ 集装箱堆场区（8 个箱区）
% zone 编码：1=水平运输区/通道 2=箱区 3=取货位 S 4=卸货位 D 6=前沿作业区 7=缓冲交接区

    if nargin < 2 || isempty(seed), seed = cfg.map.seed; end
    rng(seed, 'twister');
    NR = cfg.map.rows; NC = cfg.map.cols; d = cfg.map.cell_size;
    map = struct('NR', NR, 'NC', NC, 'd', d, 'seed', seed);

    %% ① 四条带
    zone = ones(NR, NC);
    zone(cfg.band.quay(1):cfg.band.quay(2), :)         = 6;
    zone(cfg.band.handover(1):cfg.band.handover(2), :) = 7;

    %% ② 箱区与障碍
    obstacle = false(NR, NC);
    blocks = struct('id', {}, 'name', {}, 'rows', {}, 'cols', {}, 'lane', {});
    c0 = cfg.yard.margin(1); r0 = cfg.band.yard(1);
    lr = cfg.yard.lane_rel;                    % 箱区内部 AGV 交接车道（块内相对列）
    for k = 1:cfg.yard.n_blocks
        c1 = c0 + (k-1)*(cfg.yard.blk_cols + cfg.yard.lane_cols) + 1;
        c2 = c1 + cfg.yard.blk_cols - 1;
        lc1 = c1 + lr(1) - 1; lc2 = c1 + lr(2) - 1;
        for j = 1:cfg.yard.n_rows
            r1 = r0 + (j-1)*(cfg.yard.blk_rows + cfg.yard.road_rows);
            r2 = min(r1 + cfg.yard.blk_rows - 1, cfg.band.yard(2));
            if r1 > cfg.band.yard(2), break; end
            zone(r1:r2, c1:c2) = 2;
            obstacle(r1:r2, c1:c2) = true;                 % 两侧箱垛（集装箱箱位）
            zone(r1:r2, lc1:lc2) = 5;                      % 箱区内部交接车道（可通行）
            obstacle(r1:r2, lc1:lc2) = false;
            blocks(end+1) = struct('id', (j-1)*cfg.yard.n_blocks + k, ...
                'name', sprintf('B%d-%d', j, k), 'rows', r1:r2, 'cols', c1:c2, ...
                'lane', lc1:lc2); %#ok<AGROW>
        end
    end

    %% 站点
    zone_info = struct('name', {}, 'rows', {}, 'cols', {}, 'type', {});
    hw = cfg.zones.half_w;
    for k = 1:numel(cfg.zones.S_cols)
        cc = cfg.zones.S_cols(k);
        c1 = max(1, cc-hw-1); c2 = min(NC, cc+hw+1);
        rr = cfg.zones.S_rows(1):cfg.zones.S_rows(2);
        zone(rr, c1:c2) = 3;
        zone_info(end+1) = struct('name', sprintf('S%d', k), 'rows', rr, 'cols', c1:c2, 'type', 'S'); %#ok<AGROW>
    end
    for k = 1:numel(cfg.zones.D_zones)
        Dz = cfg.zones.D_zones(k);
        bid = (Dz.block_row - 1)*cfg.yard.n_blocks + Dz.block_col;
        blk = [];
        for q = 1:numel(blocks)
            if blocks(q).id == bid, blk = blocks(q); break; end
        end
        if isempty(blk), continue; end
        rmid = blk.rows(1) + round(Dz.depth * (numel(blk.rows) - 1));
        rr = max(blk.rows(1), rmid-1):min(blk.rows(end), rmid+1);
        zone(rr, blk.lane) = 4;
        zone_info(end+1) = struct('name', Dz.name, 'rows', rr, 'cols', blk.lane, 'type', 'D'); %#ok<AGROW>
    end

    %% ③ 高程场（式(2-1)）
    [X, Y] = meshgrid((1:NC)*d, (1:NR)*d);
    phi  = 2*pi*rand(1, 3);
    dirx = cos(2*pi*rand(1, 3));
    diry = sin(2*pi*rand(1, 3));
    h = zeros(NR, NC);
    for k = 1:3
        gamma = 2*pi / cfg.terrain.lambda(k);
        h = h + cfg.terrain.amp(k) * sin(gamma*(dirx(k)*X + diry(k)*Y) + phi(k));
    end
    h = h + (rand(NR, NC)*2 - 1) * cfg.terrain.noise;

    %% ④ 劣化斑块（平底坑 + 陡边）
    % 正常区地面属性的低频空间起伏（模拟地面质量的真实斑驳，避免整片同色）
    F1 = smooth_noise(NR, NC, 2.5);
    F2 = smooth_noise(NR, NC, 2.0);
    F3 = smooth_noise(NR, NC, 3.0);
    mu = cfg.terrain.mu0 + 0.07 * F1;
    Hd = cfg.terrain.H0  + 0.09 * F2;
    station_rc = zeros(numel(zone_info), 2);
    for k = 1:numel(zone_info)
        station_rc(k, :) = [round(mean(zone_info(k).rows)), round(mean(zone_info(k).cols))];
    end

    patches = struct('id', {}, 'r', {}, 'c', {}, 'radius', {}, 'depth', {}, ...
                     'slope_lon_deg', {}, 'slope_lat_deg', {}, 'cells', {});
    n_ok = 0; tries = 0;
    row_lo = cfg.band.transport(1) + 1; row_hi = cfg.band.handover(2) - 1;
    while n_ok < cfg.patch.n && tries < 600
        tries = tries + 1;
        rr = row_lo + randi(row_hi - row_lo + 1);
        cc = 4 + randi(NC - 8);
        R = cfg.patch.radius(1) + rand*(cfg.patch.radius(2) - cfg.patch.radius(1));
        if any(sqrt(sum((station_rc - [rr, cc]).^2, 2)) < cfg.patch.keepout + R), continue; end
        if n_ok > 0
            dc_ = sqrt(([patches.r] - rr).^2 + ([patches.c] - cc).^2);
            if any(dc_ < 1.6*(R + [patches.radius])), continue; end
        end
        shape = pit_shape(NR, NC, rr, cc, R, cfg.patch.ramp);
        h_try = h - shape;
        [slon_t, slat_t] = local_slopes(h_try, d);
        msk = shape > 0.02;
        tan_unit = max([abs(slon_t(msk)); abs(slat_t(msk))]);
        if tan_unit < 1e-9, continue; end
        target = deg2rad(cfg.patch.slope_deg(1) + rand*(cfg.patch.slope_deg(2) - cfg.patch.slope_deg(1)));
        D = tan(target) / tan_unit;
        h = h - D * shape;
        m2 = shape > 0.5;
        mu(m2) = cfg.patch.mu(1) + rand*(cfg.patch.mu(2) - cfg.patch.mu(1));
        Hd(m2) = cfg.patch.hard(1) + rand*(cfg.patch.hard(2) - cfg.patch.hard(1));
        n_ok = n_ok + 1;
        patches(n_ok).id = n_ok; patches(n_ok).r = rr; patches(n_ok).c = cc;
        patches(n_ok).radius = R; patches(n_ok).depth = D;
        patches(n_ok).slope_lon_deg = NaN; patches(n_ok).slope_lat_deg = NaN;
        patches(n_ok).cells = sum(m2(:));
    end

    %% ⑤ 坡度（式(2-2)(2-3)）
    [slon, slat] = local_slopes(h, d);

    %% ⑥ 地面属性
    Cb = cfg.terrain.Cb_free * (1 + 0.18 * F3);
    Cb(zone == 2) = cfg.terrain.Cb_yard;
    Cb(zone == 3 | zone == 4) = cfg.terrain.Cb_stn;
    lane = (zone == 1) | (zone == 5) | (zone == 6) | (zone == 7);
    mu(lane) = min(1, mu(lane) * 1.10);
    Cb(lane) = Cb(lane) * 0.7;
    mu = min(max(mu, 0.30), 1);
    Hd = min(max(Hd, 0.25), 1);

    [Rg, Cg] = ndgrid(1:NR, 1:NC);
    for k = 1:numel(patches)
        msk = sqrt((Rg - patches(k).r).^2 + (Cg - patches(k).c).^2) <= patches(k).radius + cfg.patch.ramp;
        patches(k).slope_lon_deg = rad2deg(max(abs(slon(msk))));
        patches(k).slope_lat_deg = rad2deg(max(abs(slat(msk))));
    end

    %% ⑦ AHP 评分（式(2-8)）
    w = cfg.terrain.w; k1 = cfg.terrain.k1; k2 = cfg.terrain.k2;
    score = w(1)*k1*(1 - mu) + w(2)*k2*(1 - Hd) + w(3)*Cb;

    %% 输出
    % ---- 障碍膨胀（1 格安全裕度）----
    obstacle_raw = obstacle;
    dil = obstacle;
    for dr = -1:1
        for dc = -1:1
            if dr == 0 && dc == 0, continue; end
            sh = circshift(obstacle, [dr dc]);
            if dr > 0, sh(1:dr, :) = false; elseif dr < 0, sh(end+dr+1:end, :) = false; end
            if dc > 0, sh(:, 1:dc) = false; elseif dc < 0, sh(:, end+dc+1:end) = false; end
            dil = dil | sh;
        end
    end
    obstacle = dil;                        % 规划用（含安全裕度）
    map.zone = zone; map.obstacle = obstacle; map.obstacle_raw = obstacle_raw;
    map.zone_info = zone_info; map.blocks = blocks;
    map.elevation = h; map.slope_lon = slon; map.slope_lat = slat;
    map.friction = mu; map.hardness = Hd; map.base_cost = Cb;
    map.score = score; map.score_min = min(score(:)); map.score_max = max(score(:));
    map.patches = patches; map.qc_cols = cfg.zones.S_cols;
    for k = 1:numel(zone_info)
        map.station(k).name = zone_info(k).name;
        map.station(k).r = round(mean(zone_info(k).rows));
        map.station(k).c = round(mean(zone_info(k).cols));
    end
end

function s = pit_shape(NR, NC, rc, cc, R, ramp)
    [Rg, Cg] = ndgrid(1:NR, 1:NC);
    rr = sqrt((Rg - rc).^2 + (Cg - cc).^2);
    s = zeros(NR, NC);
    s(rr <= R) = 1;
    idx = (rr > R) & (rr <= R + ramp);
    s(idx) = 0.5 * (1 + cos(pi * (rr(idx) - R) / ramp));
end

function [slon, slat] = local_slopes(h, d)
    [NR, NC] = size(h);
    slon = zeros(NR, NC); slat = zeros(NR, NC);
    for r = 1:NR
        for c = 1:NC
            if r == 1,      dr = h(2, c) - h(1, c);
            elseif r == NR, dr = h(NR, c) - h(NR-1, c);
            else,           dr = (h(r+1, c) - h(r-1, c)) / 2;
            end
            if c == 1,      dc = h(r, 2) - h(r, 1);
            elseif c == NC, dc = h(r, NC) - h(r, NC-1);
            else,           dc = (h(r, c+1) - h(r, c-1)) / 2;
            end
            slon(r, c) = atan(dr / d);
            slat(r, c) = atan(dc / d);
        end
    end
end
function F = smooth_noise(NR, NC, sig)
% 低频平滑随机场（归一化到 [-1,1]），用于地面属性的空间起伏
    n = max(1, ceil(3*sig));
    x = -n:n;
    k = exp(-(x.^2) / (2*sig^2));
    k = k' * k; k = k / sum(k(:));
    F = conv2(randn(NR, NC), k, 'same');
    m = max(abs(F(:)));
    if m > 0, F = F / m; end
end