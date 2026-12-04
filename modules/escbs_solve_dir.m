function res = escbs_solve_dir(cfg, map, fleet, opt)
% ESCBS_SOLVE_DIR  escbs_solve.m 的【方向感知判据 / 精确低层】副本
%
%   ★ 与 escbs_solve.m 的唯一差别：外层约束树调用 th_cbs_st_dir（th_conflict_dir，
%     d_cross 由调用方在 cfg.cbs.d_cross 注入），而不是 th_cbs -> th_cbs_st（旧判据 +
%     截断低层）。重启逻辑、best 选取、能量反馈重排、f 的算法逐字未改。
%   ★ 原 escbs_solve.m / th_cbs.m / th_cbs_st*.m 一律未修改。
%
%   ★ 口径等价性：把 cfg.cbs.d_cross 退回 3.0 时，本文件与 escbs_solve.m 在同一
%     实例同一 R 上结果应逐位相同（见 runs/pso_compare.md 的等价性自检）。
%
% 输入  opt.R（缺省 cfg.escbs.N_update）、opt.max_time、其余透传给 th_cbs_st_dir
% 输出  res.best-ish：res.success / paths / E_total / E_phys / T_total / makespan
%        / nodes / n_yield / timeout / time / f / R / log

    if nargin < 4, opt = struct(); end
    if ~isfield(opt,'R') || isempty(opt.R), opt.R = cfg.escbs.N_update; end
    if ~isfield(opt,'w_T') || isempty(opt.w_T), opt.w_T = cfg.cbs.w_T; end
    if ~isfield(opt,'max_time') || isempty(opt.max_time), opt.max_time = cfg.cbs.max_time; end

    o = opt;  o.mode = 'escbs';  o.allowYield = true;  o.useBias = true;

    [prio, ~] = th_priority(cfg, fleet);
    N = numel(fleet);

    best = struct('success', false, 'paths', {{}}, 'E_total', inf, 'E_phys', inf, ...
                  'T_total', inf, 'makespan', inf, 'nodes', 0, 'n_branch', 0, ...
                  'n_conflict', 0, 'n_yield', 0, 'n_yield_gen', 0, 'n_low', 0, ...
                  'timeout', false, 'f', inf);
    log = struct('r',{}, 'success',{}, 'E_total',{}, 'E_phys',{}, 'T_total',{}, ...
                 'makespan',{}, 'nodes',{}, 'n_yield',{}, 'time',{});

    tRestart = 0;
    for r = 1:opt.R
        o.prio = prio;                       % 与 escbs_solve.m 同样下发（供等价性对照）
        o.max_time = opt.max_time;
        t1 = tic;
        cur = th_cbs_st_dir(cfg, map, fleet, o);
        tRestart = tRestart + toc(t1);

        fk = inf;
        if cur.success, fk = cur.E_total + o.w_T * cur.T_total; end
        log(end+1) = struct('r', r, 'success', cur.success, 'E_total', cur.E_total, ...
                            'E_phys', cur.E_phys, 'T_total', cur.T_total, ...
                            'makespan', cur.makespan, 'nodes', cur.nodes, ...
                            'n_yield', cur.n_yield, 'time', cur.time); %#ok<AGROW>
        if cur.success && fk < best.f
            best = cur;  best.f = fk;  best.prio = prio;
        end

        % ---- 能量反馈重排（与 escbs_solve.m 逐字相同）----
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
            prio = prio + 0.3 * evec / mx;
            prio = (prio - min(prio)) / max(max(prio) - min(prio), 1e-12);
        end
    end

    res = best;
    res.R    = opt.R;
    res.log  = log;
    res.mode = 'escbs';
    res.time_restart = tRestart;      % 纯重启耗时（不含建图）
end
