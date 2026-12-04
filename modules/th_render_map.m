function th_render_map(ax, map, cfg, opt)
% TH_RENDER_MAP  地图可视化（2D 俯视 / 3D 曲面）
%
% 视觉语言（对齐图 2-3 与老代码）：
%   ① 场量热力图只画在可通行单元上（箱区处留白），单色渐变 + 8 档离散；
%   ② 箱区 = 浅灰底 + 深灰轮廓 + 黑色舱格线（每 3 m 一条，沿纵深）；
%   ③ 道路网 = 灰色虚线中心线（纵向通道 / 排间道路 / 运输区与交接区主通道）；
%   ④ 岸桥 = T 形（大梁 + 横担）；码头前沿线 = 粗黑实线；
%   ⑤ 站点 = 实心标记 + 10 号加粗白底标签（S 圆点、D 方块），不与岸桥重叠。
%
% opt.mode '2D'(默认)|'3D'；opt.field 见 pick_field；opt.overlay 同前

    if nargin < 4, opt = struct(); end
    if ~isfield(opt, 'mode'),  opt.mode = '2D'; end
    if ~isfield(opt, 'field'), opt.field = 'score'; end
    if ~isfield(opt, 'overlay'), opt.overlay = struct(); end
    ov = opt.overlay;
    def = {'stations', true; 'patches', true; 'obstacle', true; 'lanes', true;
           'qc', true; 'hatch', true; 'paths', {{}}; 'path_colors', {{}}; 'title', ''; 'colorbar', true; 'legend', true;
           'label_fs', 8; 'label_box', true};
    for i = 1:size(def, 1)
        if ~isfield(ov, def{i,1}), ov.(def{i,1}) = def{i,2}; end
    end

    d = map.d; NR = map.NR; NC = map.NC;
    xe = (1:NC) * d; ye = (1:NR) * d;
    [X, Y] = meshgrid(xe, ye);
    [C, clabel, cmode, cmin, cmax] = pick_field(map, opt.field);
    cm = make_cmap(cmode, 8);

    CLA  = [0.000 0.447 0.741];  CLAF = [0.000 0.447 0.741];
    CDA  = [0.850 0.325 0.098];  CDAF = [0.850 0.325 0.098];
    CPR  = [0.753 0.000 0.000];
    CLN  = [0.560 0.560 0.560];
    CBLK = [0.960 0.960 0.960];
    CEDG = [0.300 0.300 0.300];
    CHAT = [0.130 0.130 0.130];
    FS   = 10;                    % 站点标签字号

    cla(ax);
    if strcmpi(opt.mode, '3D')
        surf(ax, X, Y, map.elevation, C, 'EdgeColor', 'none');
        set(ax, 'YDir', 'reverse'); view(ax, -37.5, 32);
        axis(ax, 'tight'); grid(ax, 'on'); colormap(ax, cm); clim(ax, [cmin cmax]);
        xlabel(ax, 'x (m) 岸线方向'); ylabel(ax, 'y (m) 纵深方向'); zlabel(ax, '高程 h (m)');
        if ov.colorbar, cb = colorbar(ax); cb.Label.String = clabel; end
        hold(ax, 'on');
        if ov.obstacle && any(map.obstacle(:))
            M3 = map.obstacle;
            if isfield(map, 'obstacle_raw'), M3 = map.obstacle_raw; end
            contour3(ax, X, Y, map.elevation, double(M3), 0.5, 'LineColor', CEDG, 'LineWidth', 0.4);
        end
    else
        RGB = field_to_rgb(C, cm, cmin, cmax);
        MRAW = map.obstacle;
        if isfield(map, 'obstacle_raw'), MRAW = map.obstacle_raw; end
        RGB = paint_mask(RGB, MRAW, CBLK);
        image(ax, 'XData', xe, 'YData', ye, 'CData', RGB);
        set(ax, 'YDir', 'reverse'); axis(ax, 'image'); grid(ax, 'off');
        xlabel(ax, 'x (m) 岸线方向'); ylabel(ax, 'y (m) 纵深方向');
        colormap(ax, cm); clim(ax, [cmin cmax]);
        if ov.colorbar, cb = colorbar(ax); cb.Label.String = clabel; end
        hold(ax, 'on');
    end

    zoff = 0.3;
    zz = @(x, y) interp2(X, Y, map.elevation, x, y, 'nearest');

    % ================= ① 道路网（虚线中心线） =================
    hL = plot(ax, NaN, NaN, '--', 'Color', CLN, 'LineWidth', 1.0, 'DisplayName', '道路中心线');
    if ov.lanes && isfield(map, 'blocks') && ~isempty(map.blocks)
        c0 = cfg.yard.margin(1);
        for k = 1:cfg.yard.n_blocks-1
            xm = (c0 + k*(cfg.yard.blk_cols + cfg.yard.lane_cols) - cfg.yard.lane_cols/2) * d;
            plot(ax, [xm xm], [cfg.band.handover(1)*d, cfg.band.yard(2)*d], '--', 'Color', CLN, 'LineWidth', 0.9);
        end
        for j = 1:cfg.yard.n_rows-1
            ym = (cfg.band.yard(1) + j*(cfg.yard.blk_rows + cfg.yard.road_rows) - cfg.yard.road_rows/2) * d;
            plot(ax, [xe(1) xe(end)], [ym ym], '--', 'Color', CLN, 'LineWidth', 0.9);
        end
        for yy = [mean(cfg.band.transport), mean(cfg.band.handover)]
            plot(ax, [xe(1) xe(end)], [yy yy]*d, '--', 'Color', CLN, 'LineWidth', 1.2);
        end
    end

    % ================= ② 箱区（浅灰底 + 轮廓 + 舱格线） =================
    hB = plot(ax, NaN, NaN, 's', 'MarkerSize', 9, 'MarkerEdgeColor', CEDG, ...
        'MarkerFaceColor', CBLK, 'DisplayName', '箱区（集装箱堆存）');
    if isfield(map, 'blocks') && ~isempty(map.blocks)
        for k = 1:numel(map.blocks)
            rr = map.blocks(k).rows; cc = map.blocks(k).cols;
            x1 = (cc(1)-0.5)*d; x2 = (cc(end)+0.5)*d;
            y1 = (rr(1)-0.5)*d; y2 = (rr(end)+0.5)*d;
            lc = [];
            if isfield(map.blocks(k), 'lane'), lc = map.blocks(k).lane; end
            if ov.hatch && strcmpi(opt.mode, '2D')
                for c = cc(1):cc(end)
                    if any(c == lc), continue; end        % 交接车道处不画舱格线
                    xc = (c-0.5)*d;
                    plot(ax, [xc xc], [y1 y2], '-', 'Color', CHAT, 'LineWidth', 0.35);
                end
            end
            if ~isempty(lc)                            % 箱区内部交接车道的中心线
                xm = mean(lc) * d;
                plot(ax, [xm xm], [y1 y2], '-.', 'Color', [0.35 0.35 0.75], 'LineWidth', 1.0);
            end
            plot(ax, [x1 x2 x2 x1 x1], [y1 y1 y2 y2 y1], '-', 'Color', CEDG, 'LineWidth', 1.0);
        end
    end

    % ================= ③ 码头前沿线 + 岸桥（T 形） =================
    if ov.qc
        plot(ax, [xe(1) xe(end)], [0.5 0.5]*d, '-', 'Color', [0.15 0.15 0.15], 'LineWidth', 2.4);
        if isfield(map, 'qc_cols')
            yq1 = 1.2*d; yq2 = (cfg.band.quay(2) - 1.5)*d;
            for k = 1:numel(map.qc_cols)
                xq = map.qc_cols(k) * d;
                plot(ax, [xq xq], [yq1 yq2], '-', 'Color', [0.30 0.30 0.30], 'LineWidth', 2.2);        % 大梁
                plot(ax, xq + [-2 2]*d, [yq1 yq1], '-', 'Color', [0.30 0.30 0.30], 'LineWidth', 3.0);  % 横担
            end
        end
    end

    % ================= ④ 站点（实心标记 + 大号白底标签） =================
    hS = plot(ax, NaN, NaN, 'o', 'MarkerSize', 9, 'MarkerEdgeColor', CLA, ...
        'MarkerFaceColor', CLAF, 'DisplayName', '取货位 S');
    hD = plot(ax, NaN, NaN, 's', 'MarkerSize', 9, 'MarkerEdgeColor', CDA, ...
        'MarkerFaceColor', CDAF, 'DisplayName', '卸货位 D');
    if ov.stations && isfield(map, 'zone_info')
        for k = 1:numel(map.zone_info)
            rr = map.zone_info(k).rows; cc = map.zone_info(k).cols;
            xc = mean(cc) * d; yc = mean(rr) * d;
            if strcmp(map.zone_info(k).type, 'S')
                mk = 'o'; ce = CLA; dy = 0.28 * (diff(cfg.band.quay) + 1) * d;
            else
                mk = 's'; ce = CDA; dy = -0.28 * (diff(cfg.band.handover) + 1) * d;
            end
            if strcmpi(opt.mode, '2D')
                plot(ax, xc, yc, mk, 'MarkerSize', 6, 'MarkerEdgeColor', ce, 'MarkerFaceColor', ce);
                if ov.label_box
                    text(ax, xc, yc + dy, map.zone_info(k).name, 'Color', [0.05 0.05 0.05], ...
                        'FontWeight', 'bold', 'FontSize', ov.label_fs, 'HorizontalAlignment', 'center', ...
                        'BackgroundColor', 'w', 'Margin', 1.5);
                else
                    text(ax, xc, yc + dy, map.zone_info(k).name, 'Color', [0.05 0.05 0.05], ...
                        'FontWeight', 'bold', 'FontSize', ov.label_fs, 'HorizontalAlignment', 'center');
                end
            else
                plot3(ax, xc, yc, zz(xc, yc) + zoff, mk, 'MarkerSize', 8, ...
                    'MarkerEdgeColor', ce, 'MarkerFaceColor', ce);
                text(ax, xc, yc, zz(xc, yc) + zoff + 2, map.zone_info(k).name, 'Color', [0.1 0.1 0.1], ...
                    'FontWeight', 'bold', 'FontSize', FS);
            end
        end
    end

    % ================= ⑤ 劣化斑块 =================
    hP = plot(ax, NaN, NaN, '--', 'Color', CPR, 'LineWidth', 1.4, 'DisplayName', '劣化斑块');
    if ov.patches && isfield(map, 'patches')
        tt = linspace(0, 2*pi, 80);
        for k = 1:numel(map.patches)
            pk = map.patches(k);
            xs = pk.c*d + (pk.radius + cfg.patch.ramp)*d*cos(tt);
            ys = pk.r*d + (pk.radius + cfg.patch.ramp)*d*sin(tt);
            if strcmpi(opt.mode, '2D')
                plot(ax, xs, ys, '--', 'Color', CPR, 'LineWidth', 1.4);
            else
                plot3(ax, xs, ys, zz(xs, ys) + zoff, '--', 'Color', CPR, 'LineWidth', 1.4);
            end
        end
    end

    % ================= ⑥ 路径 =================
    for i = 1:numel(ov.paths)
        pth = ov.paths{i};
        if isempty(pth), continue; end
        col = CPR;
        if isfield(ov, 'path_colors') && numel(ov.path_colors) >= i && ~isempty(ov.path_colors{i})
            col = ov.path_colors{i};
        end
        if strcmpi(opt.mode, '2D')
            plot(ax, pth(:,1), pth(:,2), '-', 'Color', col, 'LineWidth', 2.2);
        else
            plot3(ax, pth(:,1), pth(:,2), zz(pth(:,1), pth(:,2)) + zoff, '-', 'Color', col, 'LineWidth', 2.2);
        end
    end

    % ================= ⑦ 图例 =================
    if ov.legend
        hG = plot(ax, NaN, NaN, 's', 'MarkerSize', 9, 'MarkerEdgeColor', [0.6 0.6 0.6], ...
            'MarkerFaceColor', [1 1 1], 'DisplayName', '可通行地面');
        lg = legend(ax, [hG hB hS hD hP hL], 'Location', 'northoutside', ...
            'Orientation', 'horizontal', 'Box', 'off');
        lg.FontSize = 9;
    end

    if ~isempty(ov.title), title(ax, ov.title); end
    hold(ax, 'off');
end

function [C, clabel, cmode, cmin, cmax] = pick_field(map, field)
    switch lower(field)
        case 'elevation', C = map.elevation;          clabel = '高程 h (m)';               cmode = 'elev';
        case 'slope_lat', C = rad2deg(map.slope_lat); clabel = '横向坡度 \theta_{lat} (°)'; cmode = 'bad';
        case 'slope_lon', C = rad2deg(map.slope_lon); clabel = '纵向坡度 \theta_{lon} (°)'; cmode = 'bad';
        case 'friction',  C = map.friction;           clabel = '附着系数 \mu';              cmode = 'good';
        case 'hardness',  C = map.hardness;           clabel = '地面硬度 H';                cmode = 'good';
        case 'obstacle',  C = double(map.obstacle);   clabel = '箱区（1 = 不可通行）';       cmode = 'bw';
        otherwise,        C = map.score;              clabel = '综合地形评分 C_{terrain}';  cmode = 'bad';
    end
    if strcmp(cmode, 'bw')
        cmin = 0; cmax = 1;
    else
        v = C(:); v = v(isfinite(v));
        cmin = pctile(v, 2); cmax = pctile(v, 98);
        if cmax - cmin < 1e-9, cmax = cmin + 1; end
    end
end

function cm = make_cmap(mode, n)
    switch mode
            case 'elev', anchors = [1 1 1; 0.788 0.839 0.894; 0.357 0.498 0.651];
        case 'good', anchors = [1 1 1; 0.800 0.910 0.812; 0.180 0.490 0.310];
        case 'bw',   anchors = [1 1 1; 0 0 0];
        otherwise,   anchors = [1 1 1; 0.996 0.878 0.714; 0.909 0.529 0.290; 0.690 0.227 0.180];
    end
    xi = linspace(1, size(anchors, 1), n);
    cm = interp1(1:size(anchors,1), anchors, xi, 'linear');
    cm = min(max(cm, 0), 1);
end

function RGB = field_to_rgb(C, cm, cmin, cmax)
    t = (C - cmin) / (cmax - cmin);
    t = min(max(t, 0), 1);
    idx = 1 + round(t * (size(cm, 1) - 1));
    RGB = reshape(cm(idx(:), :), [size(C, 1), size(C, 2), 3]);
end

function RGB = paint_mask(RGB, msk, color)
    for ch = 1:3
        layer = RGB(:, :, ch);
        layer(msk) = color(ch);
        RGB(:, :, ch) = layer;
    end
end

function p = pctile(v, pct)
    v = sort(v(:));
    n = numel(v);
    if n == 0, p = 0; return; end
    idx = max(1, min(n, round(pct/100*n)));
    p = v(idx);
end