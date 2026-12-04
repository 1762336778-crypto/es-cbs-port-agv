function res = escbs_solve(cfg, map, fleet, opt)
% ESCBS_SOLVE  ES-CBS 外层：重启 + 能量反馈重排优先级（小论文版 v1.0）
%
%   一次"重启"= 用当前优先级跑一遍完整约束树（th_cbs），记录解，
%   再按各车实际物理能耗重排优先级（能耗高者次轮更优先），跑下一轮。
%
% ★ 与旧版的差别（对应 R7-6 / R8-8）
%   旧版用 PSO 在【解析代理】上选重启数 N*（代理与真实规划无关，见附录 A）。
%   现版把重启数 R 当【离线标定的超参数】：由 escbs_calib_interval.m 在标定场景上
%   逐档实测，取"时间预算内达到最优或平台"的最小 R；求解时固定，不再由代理现算。
%
% 输入  opt.R（缺省 cfg.escbs.N_update）、opt.max_time、其余透传给 th_cbs
% 输出  res.best / res.log / res.R

    if nargin < 4, opt = struct(); end
    if ~isfield(opt,'R') || isempty(opt.R), opt.R = cfg.escbs.N_update; end
    if ~isfield(opt,'w_T') || isempty(opt.w_T), opt.w_T = cfg.cbs.w_T; end
    o = opt;  o.mode = 'escbs';

    [prio, ~] = th_priority(cfg, fleet);
    N = numel(fleet);

    best = struct('success', false, 'paths', {{}}, 'E_total', inf, 'E_phys', inf, ...
                  'T_total', inf, 'makespan', inf, 'nodes', 0, 'n_branch', 0, ...
                  'n_conflict', 0, 'n_yield', 0, 'n_yield_gen', 0, 'n_low', 0, ...
                  'timeout', false, 'f', inf);
    log = struct('r',{}, 'success',{}, 'E_total',{}, 'E_phys',{}, 'T_total',{}, ...
                 'makespan',{}, 'nodes',{}, 'n_yield',{}, 'time',{});

    for r = 1:opt.R
        o.prio = prio;
        if isfield(o,'dbg'), o.dbg = false; end
        cur = th_cbs(cfg, map, fleet, o);
        fk = inf;
        if cur.success, fk = cur.E_total + o.w_T * cur.T_total; end
        log(end+1) = struct('r', r, 'success', cur.success, 'E_total', cur.E_total, ...
                            'E_phys', cur.E_phys, 'T_total', cur.T_total, ...
                            'makespan', cur.makespan, 'nodes', cur.nodes, ...
                            'n_yield', cur.n_yield, 'time', cur.time); %#ok<AGROW>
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
            prio = prio + 0.3 * evec / mx;
            prio = (prio - min(prio)) / max(max(prio) - min(prio), 1e-12);
        end
    end

    res = best;
    res.R    = opt.R;
    res.log  = log;
    res.mode = 'escbs';
end
