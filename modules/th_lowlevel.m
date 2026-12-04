function r = th_lowlevel(cfg, map, src_rc, goal_rc, S, o)
% TH_LOWLEVEL  低层求解器统一入口（第 4 章补充实验新增，最小侵入）
%
% 目的：让同一套高层（th_cbs 的 run_indep / run_greedy / run_ct）可以在两种
% 低层之间切换，从而做「公平基座」对照 —— 原 §4.5.2/§4.5.3 的 CBS/ICBS 用的是
% 路径级低层（无时间维、不能原地等待），只能靠空间约束逼车绕行，因此那组对比
% 实际测的是"有没有让行"，而不是"谁的搜索策略更好"。
%
% 派发规则（字段 o.method）：
%   'astar'   （默认）→ th_astar   路径级 ES-A*，状态 (r,c,θ)，第 3 章原口径，
%                                   行为与改动前逐位一致。
%   'astar_t'          → th_astar_t 时空 ES-A*，状态 (r,c,θ,k)，动作含事件驱动的
%                                   有界原地等待；其余（基元库、UTEC 代价、安全
%                                   判据、障碍扫掠、几何兜底、返回结构）与
%                                   th_astar 完全一致。
%
% 注意：两个低层的返回结构逐字段同形，故调用方无需分支。
%
% 输入 / 输出：同 th_astar（opt 里多一个可选字段 method）。

    if nargin < 6 || isempty(o), o = struct(); end
    if ~isfield(o, 'method') || isempty(o.method), o.method = 'astar'; end

    switch lower(o.method)
        case 'astar_t'
            r = th_astar_t(cfg, map, src_rc, goal_rc, S, o);
        otherwise
            r = th_astar(cfg, map, src_rc, goal_rc, S, o);
    end
end
