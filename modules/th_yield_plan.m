function [t2, dt2, ok] = th_yield_plan(cfg, occ, tStop, dtHold, tConf)
%TH_YIELD_PLAN 让行停车点的回溯规划（ES-CBS 时空解耦的第三道关口）
%
%   [t2, dt2, ok] = th_yield_plan(cfg, occ, tStop, dtHold, tConf)
%
%   输入：
%     cfg    —— 全局配置（用到 cfg.cbs.dt）
%     occ    —— 低优先级车的时空占用（th_occ 输出）
%     tStop  —— th_yield_delay 建议的停等时刻
%     dtHold —— th_yield_delay 建议的等待时长
%     tConf  —— 冲突时刻
%   输出：
%     t2, dt2 —— 修正后的停等时刻与等待时长（保证 t2 + dt2 == tStop + dtHold）
%     ok      —— 是否给出可行方案（恒为 true；保留以便调用点沿用统一写法）
%
%   背景（2026-10-09 实测，LOW 档让行循环第 3 轮）：
%     th_yield_delay 给出的 tStop 可能离冲突点太近 —— tStop = 62.10 s、冲突 t = 63.60 s，
%     间隔仅 1.5 s ⇒ 6 m/s 只走 9 m，不满足 th_can_yield 的
%     「停等点→冲突点沿路距离 ≥ 满速制动距离 v_max²/(2·a_brake) = 12 m」，
%     于是让行被拒、转硬分支；每次硬分支要跑 2 次 A*（约 100 s），
%     600 s 时限内只展开 7 个节点就超时，让行机制形同废止。
%
%   对策：保持【重新出发时刻 = tStop + dtHold】不变，把停车点整体向前挪到最早可行时刻 t2，
%     等待时长同步加长 (tStop - t2)。物理上车辆到达冲突点的时刻不变 ⇒ 错开条件依然满足；
%     停车点更早 ⇒ 留给制动的沿路距离更充足。而 yield_cost(cfg,S) 只与质量与满速动能有关、
%     与 dtHold 无关 ⇒ 该调整【不增加能耗代价】，只是把"停在原地等"换成"早点停、多等一会"。
%     最坏退化为起点等待（t2 = 0，而 th_can_yield 对 t2 <= dt 恒返回 true），因此恒有解。
%
%   见 th_yield_delay.m（算该等多久）、th_can_yield.m（判能不能等）、th_hold.m（执行等待）。

    t2 = tStop;
    dt2 = dtHold;
    ok = th_can_yield(cfg, occ, t2, tConf);
    if ok, return; end

    tt = cfg.cbs.dt;
    while tt <= tStop + 1e-9
        cand = max(0, tStop - tt);
        if th_can_yield(cfg, occ, cand, tConf)
            t2 = cand;  dt2 = dtHold + (tStop - cand);  ok = true;  return;
        end
        tt = tt + cfg.cbs.dt;
    end

    % 兜底：退化为起点等待（重新出发时刻仍为 tStop + dtHold）
    t2 = 0;  dt2 = dtHold + tStop;  ok = true;
end
