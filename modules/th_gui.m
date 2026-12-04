function th_gui()
% TH_GUI  港口重载 AGV 路径规划可视化界面（按钮流程参考老代码 CBS_GUI）
%
% 操作顺序：① 生成港口地图 → ② 开始路径规划 → ③ 播放 AGV 动画
%           ④ 3D 地形视图 → ⑤ 车辆参数设置 → ⑥ 导出结果
%
% 参数来源单一真源：th_config.m；地图 th_port_map.m；搜索 th_astar.m；绘制 th_render_map.m

    cfg0 = th_config();
    S = struct('cfg', cfg0, 'map', [], 'res', [], 'paths', {{}}, 'path_colors', {{}}, 'fleet', []);
    S.map = th_port_map(cfg0, cfg0.map.seed);

    fig = uifigure('Name', '港口重载 AGV 路径规划系统（大论文第 3 章）', 'Position', [60 50 1300 800]);
    gl = uigridlayout(fig, [1 2]);
    gl.ColumnWidth = {360, '1x'}; gl.RowHeight = {'1x'}; gl.Padding = [8 8 8 8]; gl.ColumnSpacing = 10;

    pnl = uipanel(gl, 'Title', '控制面板');
    pg = uigridlayout(pnl, [50 2]);
    pg.RowHeight = repmat({26}, 1, 50); pg.ColumnWidth = {'1x', 128};
    pg.Padding = [6 6 6 6]; pg.RowSpacing = 4;

    ax = uiaxes(gl);
    C = struct(); row = 0;

    function lbl(t)
        row = row + 1;
        l = uilabel(pg, 'Text', t); l.Layout.Row = row; l.Layout.Column = [1 2];
        l.FontWeight = 'bold'; l.FontColor = [0.10 0.25 0.55];
    end
    function place(h, t)
        row = row + 1;
        if nargin > 1 && ~isempty(t)
            l = uilabel(pg, 'Text', t); l.Layout.Row = row; l.Layout.Column = 1;
            h.Layout.Row = row; h.Layout.Column = 2;
        else
            h.Layout.Row = row; h.Layout.Column = [1 2];
        end
    end

    %% ===== 地图 =====
    lbl('▸ 地图设置');
    C.rows = uispinner(pg, 'Limits', [40 220], 'Value', cfg0.map.rows, 'Step', 1);   place(C.rows, '行数（纵深）');
    C.cols = uispinner(pg, 'Limits', [40 220], 'Value', cfg0.map.cols, 'Step', 1);   place(C.cols, '列数（岸线）');
    C.d    = uispinner(pg, 'Limits', [1.5 6], 'Value', cfg0.map.cell_size, 'Step', 0.5, 'ValueDisplayFormat', '%.1f');
    place(C.d, '单元边长 (m)');
    C.seed = uispinner(pg, 'Limits', [1 9999], 'Value', cfg0.map.seed, 'Step', 1);   place(C.seed, '随机种子');

    %% ===== 路况 =====
    lbl('▸ 路况');
    C.grade = uidropdown(pg, 'Items', {'良好','一般','劣化','自定义'}, ...
        'ItemsData', {'good','mid','bad','custom'}, 'Value', 'bad', ...
        'ValueChangedFcn', @(~,~) apply_grade());   place(C.grade, '路况等级');
    C.pn = uispinner(pg, 'Limits', [0 14], 'Value', cfg0.patch.n, 'Step', 1);        place(C.pn, '劣化斑块数');
    C.sl1 = uispinner(pg, 'Limits', [2 20], 'Value', cfg0.patch.slope_deg(1), 'Step', 0.5, 'ValueDisplayFormat', '%.1f');
    place(C.sl1, '斑块横坡下限 (°)');
    C.sl2 = uispinner(pg, 'Limits', [2 25], 'Value', cfg0.patch.slope_deg(2), 'Step', 0.5, 'ValueDisplayFormat', '%.1f');
    place(C.sl2, '斑块横坡上限 (°)');
    C.mu1 = uispinner(pg, 'Limits', [0.20 1], 'Value', cfg0.patch.mu(1), 'Step', 0.05, 'ValueDisplayFormat', '%.2f');
    place(C.mu1, '斑块附着下限');
    C.mu2 = uispinner(pg, 'Limits', [0.20 1], 'Value', cfg0.patch.mu(2), 'Step', 0.05, 'ValueDisplayFormat', '%.2f');
    place(C.mu2, '斑块附着上限');

    %% ===== 车辆 =====
    lbl('▸ 车辆');
    C.vmax = uispinner(pg, 'Limits', [1 12], 'Value', cfg0.agv.v_max, 'Step', 0.5, 'ValueDisplayFormat', '%.1f');
    place(C.vmax, 'v_max (m/s)');
    C.wmax = uispinner(pg, 'Limits', [0.2 3], 'Value', cfg0.agv.omega_max, 'Step', 0.1, 'ValueDisplayFormat', '%.2f');
    place(C.wmax, 'ω_max (rad/s)');
    C.Spay = uidropdown(pg, 'Items', {'空载 S=0','单箱 S=1','双箱 S=2'}, 'ItemsData', [0 1 2], 'Value', 2);
    place(C.Spay, '载荷状态');
    C.nagv = uispinner(pg, 'Limits', [1 10], 'Value', cfg0.fleet.n_agvs, 'Step', 1, ...
        'ValueChangedFcn', @(~,~) refresh_fleet());
    place(C.nagv, 'AGV 数量 (1~10)');

    %% ===== 按钮（老代码流程）=====
    lbl('▸ 任务链');
    C.home = uidropdown(pg, 'Items', {'S1','S2','S3','S4','S5'}, 'Value', cfg0.task.home);
    place(C.home, '起始位 home');
    C.pick1 = uidropdown(pg, 'Items', {'D1','D2','D3','D4','D5','D6'}, 'Value', cfg0.task.picks{1});
    place(C.pick1, '取货点 A');
    C.pick2 = uidropdown(pg, 'Items', {'D1','D2','D3','D4','D5','D6'}, 'Value', cfg0.task.picks{2});
    place(C.pick2, '取货点 B');
    C.drop = uidropdown(pg, 'Items', {'S1','S2','S3','S4','S5'}, 'Value', cfg0.task.drop);
    place(C.drop, '卸货点');
    lbl('▸ 操作');
    C.b1 = uibutton(pg, 'Text', '1. 生成港口地图', 'ButtonPushedFcn', @(~,~) on_gen());      place(C.b1);
    C.b2 = uibutton(pg, 'Text', '2. 开始路径规划', 'ButtonPushedFcn', @(~,~) on_plan());     place(C.b2);
    C.b3 = uibutton(pg, 'Text', '3. 播放 AGV 动画', 'ButtonPushedFcn', @(~,~) on_anim());    place(C.b3);
    C.b4 = uibutton(pg, 'Text', '4. 3D 地形视图', 'ButtonPushedFcn', @(~,~) on_toggle3d());  place(C.b4);
    C.b5 = uibutton(pg, 'Text', '5. 车辆参数设置…', 'ButtonPushedFcn', @(~,~) open_params()); place(C.b5);
    C.b6 = uibutton(pg, 'Text', '6. 导出结果', 'ButtonPushedFcn', @(~,~) on_export());      place(C.b6);
    lbl('▸ 车队状态');
    C.fleet = uilistbox(pg, 'Items', fleet_items(cfg0), 'Value', {});
    row = row + 1; C.fleet.Layout.Row = [row row+3]; C.fleet.Layout.Column = [1 2]; row = row + 3;

    C.status = uitextarea(pg, 'Editable', 'off', 'Value', {'就绪：请点击「1. 生成港口地图」'});
    row = row + 1; C.status.Layout.Row = [row row+5]; C.status.Layout.Column = [1 2]; row = row + 5;

    C.mode = '2D';
    draw(); refresh_fleet(); log_status('界面已就绪。');

    %% ================= 回调 =================
    function refresh_fleet()
        cfg = read_controls();
        C.fleet.Items = fleet_items(cfg);
    end

    function items = fleet_items(cfg)
        items = {};
        n = min(round(cfg.fleet.n_agvs), numel(cfg.fleet.home_S));
        for i = 1:n
            items{end+1} = sprintf('AGV-%d ｜ S%d→D%d→D%d→S%d→S%d ｜ 载荷 %d-%d-%d-%d ｜ 电量 %.0f%%', i, ...
                cfg.fleet.home_S(i), cfg.fleet.pickA_D(i), cfg.fleet.pickB_D(i), cfg.fleet.drop_S(i), ...
                cfg.fleet.home_S(i), cfg.fleet.pay(1), cfg.fleet.pay(2), cfg.fleet.pay(3), cfg.fleet.pay(4), ...
                100*cfg.fleet.battery(i));
        end
    end

    function cfg = read_controls()
        cfg = th_config();
        cfg.map.rows = round(C.rows.Value); cfg.map.cols = round(C.cols.Value);
        cfg.map.cell_size = C.d.Value; cfg.map.seed = round(C.seed.Value);
        cfg.patch.n = round(C.pn.Value);
        cfg.patch.slope_deg = [C.sl1.Value C.sl2.Value];
        cfg.patch.mu = [C.mu1.Value C.mu2.Value];
        cfg.agv.v_max = C.vmax.Value; cfg.agv.v_half = C.vmax.Value/2;
        cfg.agv.omega_max = C.wmax.Value;
        cfg.safety.Q = cfg.safety.Q;    % 可用「5. 车辆参数设置」修改`n        cfg.fleet.n_agvs = round(C.nagv.Value);
        cfg.task.home  = C.home.Value;
        cfg.task.picks = {C.pick1.Value, C.pick2.Value};
        cfg.task.drop  = C.drop.Value;
    end

    function apply_grade()
        switch C.grade.Value
            case 'good', C.pn.Value = 0; C.sl1.Value = 4;  C.sl2.Value = 6;
                C.mu1.Value = 0.70; C.mu2.Value = 0.80;
            case 'mid',  C.pn.Value = 2; C.sl1.Value = 6;  C.sl2.Value = 8;
                C.mu1.Value = 0.55; C.mu2.Value = 0.65;
            case 'bad',  C.pn.Value = 6; C.sl1.Value = 8;  C.sl2.Value = 12;
                C.mu1.Value = 0.35; C.mu2.Value = 0.50;
        end
    end

    function on_gen()
        try
            S.cfg = read_controls();
            S.map = th_port_map(S.cfg, S.cfg.map.seed);
            S.res = []; S.paths = {};
            draw();
            m = S.map;
            log_status(sprintf('地图已生成：%d×%d @ %.1f m（%.0f×%.0f m）｜障碍 %d 格｜斑块 %d 个｜评分 %.3f~%.3f', ...
                m.NR, m.NC, m.d, m.NC*m.d, m.NR*m.d, sum(m.obstacle(:)), numel(m.patches), m.score_min, m.score_max));
        catch ME
            uialert(fig, ME.message, '生成地图失败');
        end
    end

    function on_plan()
        try
            if isempty(S.map), uialert(fig, '请先生成地图', '提示'); return; end
            n = round(S.cfg.fleet.n_agvs);
            log_status(sprintf('规划 %d 台 AGV 的作业循环（每台 4 段），请稍候…', n)); drawnow;
            t0 = tic;
            F = th_fleet(S.cfg, S.map, struct('w_h', S.cfg.task.w_h, ...
                'max_expand', S.cfg.solver.max_expand));
            el = toc(t0);
            S.fleet = F; S.paths = {}; S.path_colors = {};
            for i = 1:F.n
                if ~isempty(F.routes{i}) && ~isempty(F.routes{i}.xy)
                    S.paths{end+1} = F.routes{i}.xy;         %#ok<AGROW>
                    S.path_colors{end+1} = F.colors{i};      %#ok<AGROW>
                end
            end
            draw();
            log_status(sprintf('车队规划完成：%d 台 ｜ 总长 %.1f m ｜ 总能耗 %.3f MJ ｜ 总时长 %.1f s ｜ 用时 %.1f s', ...
                F.n, F.L_total, F.E_total/1e6, F.T_total, el));
            log_status(sprintf('路径重叠单元数（两两之和）= %d —— 第 4 章用 ES-CBS/DPCR 消解冲突', F.overlap));
            for i = 1:F.n
                R = F.routes{i};
                log_status(sprintf('  AGV-%d：总长 %.1f m ｜ 能耗 %.3f MJ ｜ TARI 峰 %.3f ｜ 规划成功 %d', ...
                    i, R.L_total, R.E_total/1e6, R.eta_max, R.success));
            end
        catch ME
            uialert(fig, ME.message, '车队规划失败');
        end
    end
    function on_anim()
        try
            if isempty(S.paths) || isempty(S.paths{1})
                uialert(fig, '请先完成路径规划', '提示'); return;
            end
            if strcmpi(C.mode, '3D')
                log_status('动画在 2D 视图下播放更清楚，已自动切回 2D');
                C.mode = '2D'; C.b4.Text = '4. 3D 地形视图'; draw();
            end
            xy = S.paths{1};
            hold(ax, 'on');
            h = plot(ax, xy(1,1), xy(1,2), 'o', 'MarkerSize', 10, ...
                'MarkerFaceColor', [0.85 0.10 0.10], 'MarkerEdgeColor', 'k', 'LineWidth', 1.0);
            step = max(1, round(size(xy,1)/120));
            for i = 1:step:size(xy,1)
                set(h, 'XData', xy(i,1), 'YData', xy(i,2));
                drawnow limitrate; pause(0.01);
            end
            set(h, 'XData', xy(end,1), 'YData', xy(end,2)); drawnow;
            log_status('动画播放完毕。');
        catch ME
            uialert(fig, ME.message, '动画失败');
        end
    end

    function on_toggle3d()
        if strcmpi(C.mode, '2D')
            C.mode = '3D'; C.b4.Text = '4. 返回 2D 俯视图';
        else
            C.mode = '2D'; C.b4.Text = '4. 3D 地形视图';
        end
        draw();
        log_status(sprintf('已切换到 %s 视图', C.mode));
    end

    function open_params()
        dlg = uifigure('Name', '车辆与算法参数', 'Position', [420 160 430 560]);
        g = uigridlayout(dlg, [12 2]); g.RowHeight = repmat({28}, 1, 12);
        g.ColumnWidth = {'1x', 130}; g.RowSpacing = 6;
        names = {'v_max (m/s)','ω_max (rad/s)','a_max (m/s²)','空载质量 (kg)','单箱质量 (kg)', ...
                 'h_cg0 (m)','每箱质心抬升 (m)','等效轮距 (m)','TARI 阈值 Q','κ_n'};
        vals = [C.vmax.Value, C.wmax.Value, S.cfg.agv.a_max, S.cfg.agv.mass_empty, S.cfg.agv.mass_cont, ...
                S.cfg.agv.h_cg0, S.cfg.agv.dh_cg, S.cfg.agv.track, S.cfg.safety.Q, S.cfg.agv.kappa_n];
        ed = gobjects(numel(names), 1);
        for i = 1:numel(names)
            l = uilabel(g, 'Text', names{i}); l.Layout.Row = i; l.Layout.Column = 1;
            ed(i) = uieditfield(g, 'numeric', 'Value', vals(i)); ed(i).Layout.Row = i; ed(i).Layout.Column = 2;
        end
        uibutton(g, 'Text', '应用并重新生成地图', 'ButtonPushedFcn', @(~,~) do_apply());
        uibutton(g, 'Text', '取消', 'ButtonPushedFcn', @(~,~) delete(dlg));
        function do_apply()
            try
                C.vmax.Value = ed(1).Value; C.wmax.Value = ed(2).Value;
                S.cfg.agv.a_max = ed(3).Value; S.cfg.agv.mass_empty = ed(4).Value;
                S.cfg.agv.mass_cont = ed(5).Value; S.cfg.agv.h_cg0 = ed(6).Value;
                S.cfg.agv.dh_cg = ed(7).Value; S.cfg.agv.track = ed(8).Value;
                S.cfg.safety.Q = ed(9).Value; S.cfg.agv.kappa_n = ed(10).Value;
                delete(dlg); on_gen();
                log_status('参数已应用（基元库与代价将按新参数重建）');
            catch ME
                uialert(dlg, ME.message, '应用失败');
            end
        end
    end

    function on_export()
        try
            if ~exist('out', 'dir'), mkdir('out'); end
            fn = fullfile('out', sprintf('gui_%s_seed%d_%s.png', lower(C.mode), S.cfg.map.seed, datestr(now, 'HHMMSS')));
            exportgraphics(ax, fn, 'Resolution', 200);
            log_status(sprintf('已导出图片：%s', fn));
            if ~isempty(S.res)
                f2 = fullfile('out', sprintf('gui_plan_seed%d.mat', S.cfg.map.seed));
                cfg = S.cfg; map = S.map; route = S.route; %#ok<NASGU>
                save(f2, 'cfg', 'map', 'route');
                log_status(sprintf('已导出数据：%s', f2));
            end
        catch ME
            uialert(fig, ME.message, '导出失败');
        end
    end

    function draw()
        ov = struct('stations', true, 'patches', true, 'lanes', true, 'qc', true, ...
                    'hatch', true, 'paths', {S.paths}, 'path_colors', {S.path_colors}, ...
                    'title', sprintf('%s 视图 ｜ 布局 标准堆场 ｜ 种子 %d ｜ 载荷 S=%d', ...
                    C.mode, S.cfg.map.seed, C.Spay.Value));
        th_render_map(ax, S.map, S.cfg, struct('mode', C.mode, 'field', 'score', 'overlay', ov));
    end

    function log_status(msg)
        ts = datestr(now, 'HH:MM:SS');
        C.status.Value = [{sprintf('[%s] %s', ts, msg)}; C.status.Value(:)];
    end
end

function L = plen(xy)
    if size(xy,1) < 2, L = 0; return; end
    L = sum(sqrt(sum(diff(xy).^2, 2)));
end