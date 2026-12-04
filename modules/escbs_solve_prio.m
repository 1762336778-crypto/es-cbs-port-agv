function res = escbs_solve_prio(cfg, map, fleet, opt)
% ESCBS_SOLVE_PRIO  ES-CBS 外层：重启 + 能量反馈重排（【优先级真正被消费】版）
%
%   ★ 与 escbs_solve.m 的实质差别（仅两处，其余逐字相同）
%     1) 每轮重启调用 th_cbs_st_prio（= th_cbs_st_dir 的副本，在 run_ct 里读 opt.prio），
%        而不是 th_cbs -> th_cbs_st（后者一律用 th_priority(cfg,fleet) 重算，从不读 opt.prio）。
%        ⇒ 第 2..R 轮的重排优先级【真的进入】DPCR 分支选择、让行方向与偏置项 ρ(k)。
%     2) 重排公式严格按规格实现（10_规格_ES-CBS_v1.md 第 121 行 / 附录 §3.4）：
%           prio'_i = prio_i + 0.3 · E_phys_i / max(E_phys)
%        原 escbs_solve.m / escbs_solve_dir.m 在该式之后还多做一次 min-max 归一化到 [0,1]，
%        规格里没有这一步。本文件缺省【按规格原样】（opt.normPrio = false）；
%        置 opt.normPrio = true 可复现旧的归一化行为，供敏感性对照。
%
%   ★ 诊断字段（不改算法，只为回答"重排到底有没有生效"）
%        res.log(r).prio        该轮实际下发给规划器的优先级向量
%        res.log(r).prio_src    'opt.prio' / 'th_priority' / 'ones'（由 th_cbs_st_prio 回传）
%        res.log(r).ordchg      该轮优先级排序相对 DPCR 原始排序是否改变
%        res.log(r).npair_chg   相对原始排序被翻转的车对个数
%        res.log(r).dprio       该轮优先级相对原始 DPCR 的最大绝对增量 Δp
%        res.log(r).dsol        该轮解相对第 1 轮是否改变（成功位 / E_obj / E_phys / nodes）
%        res.n_reorder          实际执行的重排步数（mx > 0 的轮次）
%        res.n_ordchg / res.n_solchg / res.n_distinct_E   相应计数
%
% 输入  opt.R（缺省 cfg.escbs.N_update）、opt.max_time、opt.normPrio（缺省 false）、
%       opt.t0 及其余字段透传给 th_cbs_st_prio
% 输出  res.success / paths / E_total / E_phys / T_total / makespan / nodes / n_yield
%       / timeout / time / f / R / log / time_restart / n_reorder / n_ordchg / n_solchg

    if nargin < 4, opt = struct(); end
    if ~isfield(opt,'R') || isempty(opt.R), opt.R = cfg.escbs.N_update; end
    if ~isfield(opt,'w_T') || isempty(opt.w_T), opt.w_T = cfg.cbs.w_T; end
    if ~isfield(opt,'max_time') || isempty(opt.max_time), opt.max_time = cfg.cbs.max_time; end
    if ~isfield(opt,'normPrio') || isempty(opt.normPrio), opt.normPrio = false; end

    o = opt;  o.mode = 'escbs';  o.allowYield = true;  o.useBias = true;
    o.max_time = opt.max_time;

    [prio, ~] = th_priority(cfg, fleet);
    prio0 = prio;                       % DPCR 原始优先级（重排的基准，用于取证）
    ord0  = sortdesc(prio0);
    N = numel(fleet);

    best = struct('success', false, 'paths', {{}}, 'E_total', inf, 'E_phys', inf, ...
                  'T_total', inf, 'makespan', inf, 'nodes', 0, 'n_branch', 0, ...
                  'n_conflict', 0, 'n_yield', 0, 'n_yield_gen', 0, 'n_low', 0, ...
                  'timeout', false, 'f', inf);
    log = struct('r',{}, 'success',{}, 'E_total',{}, 'E_phys',{}, 'T_total',{}, ...
                 'makespan',{}, 'nodes',{}, 'n_yield',{}, 'time',{}, ...
                 'prio',{}, 'prio_src',{}, 'ordchg',{}, 'npair_chg',{}, ...
                 'dprio',{}, 'dsol',{});

    nReorder = 0;  nOrdChg = 0;  nSolChg = 0;
    refOk = NaN;  refE = NaN;  refEp = NaN;  refNodes = NaN;
    Eall = [];

    tRestart = 0;
    for r = 1:opt.R
        o.prio = prio;                        % ★ 真正的重排结果下发（th_cbs_st_prio 会消费它）
        if isfield(o,'dbg'), o.dbg = false; end
        t1 = tic;
        cur = th_cbs_st_prio(cfg, map, fleet, o);
        tRestart = tRestart + toc(t1);

        fk = inf;
        if cur.success, fk = cur.E_total + o.w_T * cur.T_total; end

        % ---- 取证：本轮优先级相对原始 DPCR 的偏离 ----
        ordr = sortdesc(prio);
        ordchg = ~isequal(ordr, ord0);
        npair  = npairchg(prio, prio0);
        dprio  = max(abs(prio(:) - prio0(:)));
        dsol   = false;
        if r == 1
            refOk = double(cur.success);  refE = cur.E_total;  refEp = cur.E_phys;  refNodes = cur.nodes;
        else
            % 字段全同（成功位 / E_obj / E_phys / nodes 逐位相同）才判为"解未变"
            dsol = (double(cur.success) ~= refOk) || ~(cur.E_total == refE) || ...
                   ~(cur.E_phys == refEp) || ~(cur.nodes == refNodes);
        end
        pSrc = 'n/a';
        if isfield(cur,'prio_src'), pSrc = cur.prio_src; end

        log(end+1) = struct('r', r, 'success', cur.success, 'E_total', cur.E_total, ...
                            'E_phys', cur.E_phys, 'T_total', cur.T_total, ...
                            'makespan', cur.makespan, 'nodes', cur.nodes, ...
                            'n_yield', cur.n_yield, 'time', cur.time, ...
                            'prio', prio, 'prio_src', pSrc, 'ordchg', ordchg, ...
                            'npair_chg', npair, 'dprio', dprio, 'dsol', dsol); %#ok<AGROW>

        if cur.success
            Eall(end+1) = cur.E_total; %#ok<AGROW>
            if r > 1
                if ordchg,  nOrdChg = nOrdChg + 1; end
                if dsol,    nSolChg = nSolChg + 1; end
            end
        end

        if cur.success && fk < best.f
            best = cur;  best.f = fk;  best.prio = prio;
        end

        % ---- 能量反馈重排：prio' = prio + 0.3·E_phys_i / max(E_phys) ----
        evec = zeros(1, N);
        if cur.success
            for i = 1:N
                if isfield(cur.paths{i},'E_phys') && ~isnan(cur.paths{i}.E_phys)
                    evec(i) = cur.paths{i}.E_phys;
                end
            end
        end
        mx = max(evec);
        if mx > 0
            prio = prio + 0.3 * evec / mx;                 % ★ 规格原式
            if opt.normPrio                                  % 旧实现的额外归一化（缺省关闭）
                prio = (prio - min(prio)) / max(max(prio) - min(prio), 1e-12);
            end
            if r < opt.R, nReorder = nReorder + 1; end
        end
    end

    res = best;
    res.R    = opt.R;
    res.log  = log;
    res.mode = 'escbs';
    res.time_restart = tRestart;      % 纯重启耗时（不含建图）
    res.n_reorder    = nReorder;      % 实际执行的重排步数
    res.n_ordchg     = nOrdChg;       % 其中改变了 DPCR 排序的
    res.n_solchg     = nSolChg;       % 其中使解发生变化的
    res.n_distinct_E = numel(unique(round(Eall * 1e3)));   % 各轮 E_obj 的不同取值个数
    res.prio0        = prio0;
    res.normPrio     = opt.normPrio;
end

% ---------------------------------------------------------------
function o = sortdesc(p)
% 降序排序的车辆索引（MATLAB sort 稳定 ⇒ 并列时保持原索引顺序）
    [~, o] = sort(p(:)', 'descend');
end

function n = npairchg(p, p0)
% 相对原始优先级被翻转的车对个数
    N = numel(p);  n = 0;
    for i = 1:N-1
        for j = i+1:N
            if sign(p(i) - p(j)) ~= sign(p0(i) - p0(j)), n = n + 1; end
        end
    end
end
