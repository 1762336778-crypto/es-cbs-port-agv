function tf = th_can_yield(cfg, occ, tStop, tConflict)
% TH_CAN_YIELD  让行可行性判据（正文 §4.3.3 第一步）
%
%   ① 车辆尚未启动（停等点就是起点）→ 原地等待，不需要制动距离，恒可行
%   ② 否则：停等点 → 冲突点 的【沿路距离】须不小于满速制动距离，以保证有时间减速停住
%
%   注：本函数只做路径层的可行性筛选；真正的减速、停等与再加速曲线由第 5 章生成。
%
% 输入
%   cfg        th_config()
%   occ        低优先级车的占用序列（th_occ 输出）
%   tStop      计划停等起始时刻（s）
%   tConflict  冲突发生时刻（s）
%
% 输出
%   tf         是否可行

    tf = false;
    if isempty(occ.t), return; end

    if tStop <= cfg.cbs.dt + 1e-9
        tf = true;  return;                                  % 起点等待（排队场景）
    end

    k1 = find(abs(occ.t - tStop)     < cfg.cbs.dt/2, 1);
    k2 = find(abs(occ.t - tConflict) < cfg.cbs.dt/2, 1);
    if isempty(k1) || isempty(k2), return; end

    ds  = hypot(diff(occ.x), diff(occ.y));
    % ★ 2026-10-09 修复（关键）：晚出发车辆（t0 > 0）在出发前的采样点位置被 th_occ.m 第 45-49 行
    %   置为 NaN，而 cumsum 会让 NaN 向后传播 —— 整条累计里程全变 NaN，于是 dL >= d_brake_ref
    %   恒为 false，【所有非起点停等的让行请求被无条件拒绝】。实测后果：escbs 在全工况下只让行
    %   1 次，且那唯一一次还是 tStop = 0 走了上面的早退分支；三个对照方法因此零区分度。
    %   未出发段本就不产生里程，置 0 在语义上正确（且对 t0 = 0 的车辆完全无影响）。
    %   实测数据（LOW 档，冲突 #5，i=2/j=4）：修复前 dL = NaN，修复后 dL = 93.84 m ≥ 12 m。
    ds(~isfinite(ds)) = 0;
    cum = [0; cumsum(ds)];
    dL  = cum(k2) - cum(k1);                                 % 停等点 → 冲突点的沿路距离
    tf  = (dL >= th_brake_dist(cfg, cfg.agv.v_max));
end
