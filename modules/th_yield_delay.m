function [t_hold, dt_need] = th_yield_delay(cfg, occLow, occHigh, lin_c, t_c)
% TH_YIELD_DELAY  计算让行所需的停等起始时刻与时长（正文 §4.3.3 ① 让行）
%
%   判据：低优先级车【抵达】冲突单元 lin_c 的时刻，必须晚于高优先级车【离开】该单元的时刻。
%
%   ★ 为什么不能用固定时长（如 dt_lag = 1.5 s）反复试：
%     长通道对穿时两车相向而行，停等只是把相遇点向自己身后推，每次都差一点点，
%     于是反复让行、越等越久却永远不收敛（实测 12 次让行把行程从 36.2 s 拖到 54.2 s，
%     冲突依然存在）。让行时长必须一次算够。
%
%   ★★ 2026-10-09 增补：单一【单元口径】会漏判「相邻单元但距离 ≤ d_safe」的冲突。
%     两种口径取 max：单元口径保证"同一单元先后占用"被错开，几何口径保证"近距离交错"
%     被错开，与 th_conflict 的连续距离判据口径一致。
%
%   ★★ 2026-10-19 修正（两处，均属【定位口径】错误，时空基座下才暴露）：
%     ① 口径 1 原取「两车轨迹全部共用单元」的交集。对穿同一条走廊时 common 就是整条走廊，
%        于是 t2out - t1in 退化为「对方走完全程 − 我刚进入共用段」≈ 一整个行程时长：
%        实测 N=4 / edge 冲突给出 dt_need = 51.7 s，而实际只需错开约 2 s（分支侧 nwait=1）。
%        该过度保守值经 max() 压过口径 2 的精确值，使让行凭空多等 49.7 s。
%        现口径 1 只针对冲突单元本身。
%     ② 两个口径原先都用 find(...,1) 取【首次】出现在该单元/邻域的时刻。而冲突发生在 dc.t，
%        首次出现往往早得多，于是 t2g - t1c 被算成负数 ⇒ dt_need = 0 ⇒ 让行不再生成
%        （实测 nYield 由 1 掉到 0，ES-CBS 退化为纯 CBS，完工时间回到 197.6 s）。
%        现新增可选入参 t_c = 冲突时刻：两口径均以「最接近 t_c 的采样点」定位 t1c，
%        且对方占用只取 t >= t_c 的部分（冲突之前的历史占用与本轮让行无关）。
%
% 输入
%   cfg             th_config()
%   occLow/occHigh  低 / 高优先级车的占用序列（th_occ 输出）
%   lin_c           冲突单元的线性索引（取冲突记录 dc.lin，即被约束车所在单元）
%   t_c             （可选）冲突时刻 dc.t。缺省时退化为"首次出现"的旧行为，
%                   以保证路径级基座下 th_cbs.m 的 4 参数调用逐位不变。
%
% 输出
%   t_hold   停等起始时刻（s）：取低优先级车原计划抵达时刻再提前 dt_need
%   dt_need  所需停等时长（s）；无需停等时返回 0

    if nargin < 5, t_c = NaN; end
    t_hold = 0;  dt_need = 0;
    if isempty(occLow.t) || isempty(occHigh.t), return; end
    if isempty(lin_c), return; end

    hasTc = isfinite(t_c);

    % ---- 定位：低优先级车在冲突单元上的采样点（优先取最接近冲突时刻者）----
    kAll = find(occLow.lin == lin_c);
    if isempty(kAll), return; end
    if hasTc
        [~, kk] = min(abs(occLow.t(kAll) - t_c));
        jL = kAll(kk);
    else
        jL = kAll(1);
    end
    t1c = occLow.t(jL);

    % ---- 口径 1：冲突单元本身（同一单元先后占用错开）----
    kH = find(occHigh.lin == lin_c);
    if hasTc && ~isempty(kH)
        kH = kH(occHigh.t(kH) >= t_c - 1e-9);
    end
    if ~isempty(kH)
        t2out = max(occHigh.t(kH));
        dn    = (t2out - t1c) + cfg.cbs.dt_lag;
        if dn > dt_need
            dt_need = dn;   t_hold = max(0, t1c - dt_need);
        end
    end

    % ---- 口径 2：冲突点的几何邻域（补「相邻单元但距离 <= d_safe」的漏判）----
    %   高优先级车未出发段的 x/y 为 NaN ⇒ hypot 得 NaN ⇒ 比较为 false，自动排除。
    xc = occLow.x(jL);  yc = occLow.y(jL);
    if isfinite(xc) && isfinite(yc)
        dH  = hypot(occHigh.x - xc, occHigh.y - yc);
        kHg = find(dH <= cfg.cbs.d_safe);
        if hasTc && ~isempty(kHg)
            kHg = kHg(occHigh.t(kHg) >= t_c - 1e-9);
        end
        if ~isempty(kHg)
            t2g = max(occHigh.t(kHg));
            dn  = (t2g - t1c) + cfg.cbs.dt_lag;
            if dn > dt_need
                dt_need = dn;   t_hold = max(0, t1c - dt_need);
            end
        end
    end

    if dt_need <= 0, dt_need = 0;  t_hold = 0;  return; end
end
