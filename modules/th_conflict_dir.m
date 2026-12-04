function [D, C] = th_conflict_dir(cfg, map, paths, opt)
% TH_CONFLICT_DIR  方向感知的时空冲突检测与约束生成
%
% >> 本文件是 th_conflict.m 的【纯副本】，唯一改动：vertex 判据的半径改为【方向感知】。
%    th_conflict.m 一字未动（复核：SHA256 见 runs\fp_fix_results.md 的 §0 硬约束核对）。
%
%   四类冲突（原三类 + 新增 cross 子类）：
%     vertex  顶点：同向（位移方向夹角 < π/8）且 ‖p_i(t)-p_j(t)‖₂ ≤ d_safe = 3.0 m
%     edge    边  ：p_i(t)=p_j(t+1) 且 p_j(t)=p_i(t+1)（同一时段内对穿）——未改
%     follow  跟随：同向（位移方向夹角 < π/8）且 d_safe < 间距 ≤ d_follow = 9.0 m ——未改
%     cross   交叉【新增】：非平行（夹角 ≥ π/8）且 间距 ≤ d_cross = 9.0 m
%
%   为什么加 cross（独立 footprint 复核的结论，见 draft\00_口径.md §3.7）：
%     原 vertex 判据固定用 d_safe = 3.0 m；而唯一的"纵向"保障 d_follow = 9.0 m 要求
%     两车【同向】。于是"非平行"几何（迎头 / 垂直交叉）完全落在盲带里：
%     实测 82 对车体相交的中心距全部为 5.43–8.47 m —— 既 > d_safe 又不触发 follow。
%     8 m 车长的迎头最小中心距约 8.0 m（对角情形 √(8²+3²) = 8.54 m），
%     故取 d_cross = 9.0 m（8 m + 1 m 裕度）。该值固定，不随实验调参。
%
%   口径说明（必须与本文件一起读）：
%     1) 【判据半径】同向 → d_safe（原样）；非平行 → d_cross。二者互不与对方混用。
%     2) 【静止车】ux=uy=0 时方向未定义，same_dir 返回 false ⇒ 按【非平行】处理，
%        受 d_cross 管辖。理由：8 m 车体即使静止仍占满一条 3 m 车道，
%        其"朝向"不可由位移推得，取保守侧（更远即判冲突），不取宽松侧。
%     3) 【类型标注】d ≤ d_safe 仍标 'vertex'（与原判据同一语义，便于与旧结果逐项对照）；
%        d_safe < d ≤ d_cross 且非平行 标 'cross'。约束生成对两者【完全同构】，
%        故类型只是标签，不改变求解行为（合并步骤按类型分段，见下）。
%     4) 【分辨率】检测沿用 th_occ 的 0.2 s 采样（与 d_safe 口径同源），
%        连续时间（0.02 s）的残余漏检由 th_footprint_audit 后验复核量化，不在本文件内补偿。
%
%   约束生成（与原文件同构）：
%     vertex / cross → 双方各禁【两个单元】（冲突区域整体封一个时间窗）
%     edge   → 禁入对方相邻两个单元，时间窗 [t, t+Δt]
%     follow → 只对【后车】生成
%
% 输入
%   cfg, map   配置与地图
%   paths      1×N cell，每项为 th_astar 返回结构（需含 xy / ttrace / success）
%   opt        可选覆盖：.d_safe .d_follow .d_cross .dt_lag .dt .dt_st .join_gap
%
% 输出
%   D   冲突数组（按时刻升序），字段 i, j, t, type, lin（type ∈ vertex/cross/edge/follow）
%   C   结构体 .first / .Ci / .Cj / .occ

    if nargin < 4, opt = struct(); end
    if ~isfield(opt,'d_safe'),    opt.d_safe    = cfg.cbs.d_safe;   end
    if ~isfield(opt,'d_follow'),  opt.d_follow  = cfg.cbs.d_follow; end
    if ~isfield(opt,'dt_lag'),    opt.dt_lag    = cfg.cbs.dt_lag;   end
    if ~isfield(opt,'dt'),        opt.dt        = cfg.cbs.dt;       end
    % ★ d_cross：非平行几何的顶点判据半径（m）。缺省取 cfg.cbs.d_cross（运行时注入，
    %   不写进 th_config.m）；两者都缺时退回 9.0 m 并在下方给出硬性校验。
    if ~isfield(opt,'d_cross') || isempty(opt.d_cross)
        if isfield(cfg.cbs,'d_cross') && ~isempty(cfg.cbs.d_cross)
            opt.d_cross = cfg.cbs.d_cross;
        else
            opt.d_cross = 9.0;
        end
    end
    if opt.d_cross < opt.d_safe - 1e-12
        error('th_conflict_dir:d_cross', ...
              'd_cross (%.3f) 不得小于 d_safe (%.3f)：非平行判据必须包含原判据', ...
              opt.d_cross, opt.d_safe);
    end
    % dt_st / join_gap 的语义与 th_conflict.m 完全一致（见原文件的长注释）
    if ~isfield(opt,'dt_st'),     opt.dt_st     = opt.dt;           end
    if ~isfield(opt,'join_gap'),  opt.join_gap  = 2*opt.dt;         end

    N = numel(paths);

    % ---- 1) 各车时空占用序列（式4-14 的时刻分桶即建立在此之上）----
    occ = cell(1, N);
    for i = 1:N
        occ{i} = th_occ(cfg, map, paths{i}, opt.dt);
    end

    % ---- 2) 四类冲突检测（按时刻分桶，桶内两两比较）----
    D = struct('i',{}, 'j',{}, 't',{}, 'type',{}, 'lin',{});
    for i = 1:N-1
        for j = i+1:N
            oi = occ{i}; oj = occ{j};
            if isempty(oi.t) || isempty(oj.t), continue; end
            K = min(numel(oi.t), numel(oj.t));
            for k = 1:K
                dij = hypot(oi.x(k)-oj.x(k), oi.y(k)-oj.y(k));
                if dij <= opt.d_safe
                    % 原 vertex 判据（与 th_conflict.m 逐字同构）
                    D(end+1) = mkc(i, j, oi.t(k), 'vertex', oi.lin(k)); %#ok<AGROW>
                else
                    % 新增：非平行几何下把 vertex 半径放宽到 d_cross
                    if dij <= opt.d_cross && ~same_dir(oi, oj, k)
                        D(end+1) = mkc(i, j, oi.t(k), 'cross', oi.lin(k)); %#ok<AGROW>
                    end
                end
                if k < K
                    ci = [oi.lin(k), oi.lin(k+1)];
                    cj = [oj.lin(k), oj.lin(k+1)];
                    ui = [oi.ux(k), oi.uy(k)];  uj = [oj.ux(k), oj.uy(k)];
                    opp = norm(ui) > 1e-9 && norm(uj) > 1e-9 && (ui*uj') < -cos(pi/8);
                    if opp && any(ismember(ci, cj))
                        D(end+1) = mkc(i, j, oi.t(k), 'edge', oi.lin(k)); %#ok<AGROW>
                    end
                    useFollow = true;
                    if isfield(opt,'use_follow') && ~opt.use_follow, useFollow = false; end
                    if useFollow && dij > opt.d_safe && dij <= opt.d_follow && same_dir(oi, oj, k)
                        D(end+1) = mkc(i, j, oi.t(k), 'follow', oi.lin(k)); %#ok<AGROW>
                    end
                end
            end
        end
    end

    % ---- 3) 合并同类型连续冲突段（同一对车、时刻相邻者视为一段）----
    %   注：类型是合并键的一部分，故 'vertex' 与 'cross' 各自成段、不互相吞并；
    %   这是与旧版在【统计计数】上的差别，对约束生成无影响。
    if ~isempty(D)
        keep = true(1, numel(D));
        for q = 2:numel(D)
            if strcmp(D(q).type, D(q-1).type) && D(q).i == D(q-1).i && D(q).j == D(q-1).j && ...
               (D(q).t - D(q-1).t) <= opt.join_gap + 1e-9
                keep(q) = false;
            end
        end
        D = D(keep);
        [~, ord] = sort([D.t]);
        D = D(ord);
    end

    % ---- 4) 对最早冲突生成双方约束 ----
    C = struct('first', 0, 'Ci', [], 'Cj', [], 'occ', {occ});
    if isempty(D), return; end
    C.first = 1;
    dc = D(1);
    oi = occ{dc.i}; oj = occ{dc.j};
    k = find(abs(oi.t - dc.t) < opt.dt/2, 1);
    if isempty(k), k = 1; end
    kp = min(k+1, numel(oj.lin));

    % 时间窗宽度：必须 ≥ 低层时间片，否则约束落进片内被跳过（原文件的长注释，语义未改）
    tw = max(opt.dt, opt.dt_st);

    switch dc.type
        case {'vertex','cross'}
            % 'cross' 与 'vertex' 的约束生成【完全同构】：双方都禁两个单元，
            % 把冲突区域整体封一个时间窗。跨判据只是"多远算冲突"，不是"怎么解"。
            %
            % 为什么不需要为 9 m 单独加宽时间窗：低层 th_astar_grid_exact 的
            % ban_margin = dtg = 1.0 s，与 tw = max(0.2, 2.0) = 2.0 s 叠加后
            % 实际禁入窗已是 ±3.0 s，覆盖 9 m / 6 m·s⁻¹ = 1.5 s 的接近时间。
            t1w = max(0, dc.t - tw);  t2w = dc.t + tw;
            C.Ci = [mkban(oi.lin(k), t1w, t2w), mkban(oj.lin(k), t1w, t2w)];
            C.Cj = [mkban(oi.lin(k), t1w, t2w), mkban(oj.lin(k), t1w, t2w)];
        case 'edge'
            C.Ci = [mkban(oj.lin(k), dc.t, dc.t + tw), ...
                    mkban(oj.lin(kp), dc.t, dc.t + tw)];
            C.Cj = [mkban(oi.lin(k), dc.t, dc.t + tw), ...
                    mkban(oi.lin(kp), dc.t, dc.t + tw)];
        case 'follow'
            twf = max(opt.dt_lag, opt.dt_st);
            C.Ci = mkban(oj.lin(k), dc.t, dc.t + twf);
            C.Cj = mkban(oi.lin(k), dc.t, dc.t + twf);
            C.rear = rear_of(oi, oj, k, dc.i, dc.j);
    end
end

% ================= 局部函数（与 th_conflict.m 逐字相同）=================

function b = mkban(lin, t1, t2)
% 构造一条 th_ban_filter 格式的禁入记录
    b = struct('cell', lin, 't1', t1, 't2', t2);
end

function tf = same_dir(oi, oj, k)
% 两车在 k 点是否同向行驶（位移方向夹角 < π/8）
%   静止（‖u‖≈0）时返回 false ⇒ 该时刻按【非平行】处理，受 d_cross 管辖（保守侧）。
    tf = false;
    ui = [oi.ux(k), oi.uy(k)];  uj = [oj.ux(k), oj.uy(k)];
    if norm(ui) < 1e-9 || norm(uj) < 1e-9, return; end
    tf = (ui * uj') > cos(pi/8);
end

function q = rear_of(oi, oj, k, i, j)
% 返回后车编号（沿二者共同行进方向投影较小者）
    ui = [oi.ux(k), oi.uy(k)];  uj = [oj.ux(k), oj.uy(k)];
    u  = ui + uj;  nu = norm(u);
    if nu < 1e-9, q = i; return; end
    u = u / nu;
    pi_ = oi.x(k)*u(1) + oi.y(k)*u(2);
    pj_ = oj.x(k)*u(1) + oj.y(k)*u(2);
    if pi_ <= pj_, q = i; else, q = j; end
end

function s = mkc(i, j, t, type, lin)
    s = struct('i', i, 'j', j, 't', t, 'type', type, 'lin', lin);
end
