function ok = th_ban_filter(cfg, map, ban, plist, use_i, ok, x0, y0, t_now)
% TH_BAN_FILTER  时空约束过滤（正文 §4.3.1(5)，式(4-18)）
%
%   对当前状态的每个候选基元展开占用模板（式4-15），凡在禁入时间窗内
%   压到禁入单元者一律剔除。用于把高层（ES-CBS）下发的时空约束注入低层
%   搜索 —— 低层的状态扩展、代价计算与开放表逻辑均不改变。
%
%   注意：正文中的时空约束是「一个禁入单元集合 + 一个时间窗」，
%   这里按【单元 × 时间窗】逐条展平，即约束 <a_i, V_C, [t_s,t_e]> 在
%   调用前应拆成 |V_C| 条 (cell, t1, t2) 记录。
%
%   ★ 2026-10-08 性能改造：禁入记录经 th_ban_prep 按【单元分桶】建立 CSR 索引，
%   查询由"线性扫描全部 K 条"降为"O(1) 定位到该单元 + 只比较该单元的记录"。
%   判定语义（哪些 (cell,t) 判为命中）与改造前逐位相同 —— 只换查找方式，
%   不换判据。效果：贪心序列规划把多台车整体占用下发给后车时（K 达数百条），
%   单次节点扩展的过滤开销由 O(28×10×K) 降为 O(28×10)，使"约束下无解"
%   情形下 A* 穷尽状态空间不再耗时数十分钟。
%
%   ban 既可传原始 1×K 结构体数组（本函数内部转调 th_ban_prep），
%   也可传 th_ban_prep 的标量输出（推荐：由 th_astar 在搜索主循环前预处理一次，
%   避免每次节点扩展都重复建索引）。
%
% 输入
%   cfg          th_config()
%   map          th_port_map() 输出
%   ban          1×K 结构体数组，字段：
%                  .cell   禁入单元的线性索引（lin = r + (c-1)*NR）
%                  .t1 .t2 禁入时间窗（绝对时刻，s）
%                或 th_ban_prep() 的标量输出（CSR 索引，字段 ptr/t1/t2/nCell/K）
%   plist        当前航向的基元列表（th_primitives 的 prims{hh}）
%   use_i        n×1，每个候选实际采用的基元索引（含半速降级档）
%   ok           n×1 逻辑，进入本函数时的可行标记
%   x0, y0       当前状态的位姿（基元起点，m）
%   t_now        当前状态的累计时刻（s）
%
% 输出
%   ok           n×1 逻辑，剔除违反约束者后的可行标记

    if isempty(ban) || isempty(plist), return; end
    dt = cfg.cbs.dt;

    I  = th_ban_prep(map, ban);          % 幂等：已是索引则原样返回
    ptr = I.ptr;  b1 = I.t1;  b2 = I.t2;  nCell = I.nCell;

    for q = find(ok(:))'
        p = plist(use_i(q));
        [cv, tr] = th_prim_occ(cfg, map, p, x0, y0, dt);
        for m = 1:numel(cv)
            c = cv(m);
            % 越界单元在索引中不存在，等价于旧版"扫遍 K 条也匹配不上"
            if c < 1 || c > nCell, continue; end
            t  = t_now + tr(m);
            lo = ptr(c) + 1;  hi = ptr(c + 1);
            for b = lo:hi
                if t >= b1(b) - 1e-9 && t <= b2(b) + 1e-9
                    ok(q) = false;  break
                end
            end
            if ~ok(q), break; end
        end
    end
end
