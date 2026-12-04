function b = th_occ2ban(occ, dt, margin)
% TH_OCC2BAN  把单车占用序列压缩为禁入记录（供 th_ban_filter 使用）
%
%   用途：贪心序列规划（4.5.2 的对照方法之一）需要把"已规划车辆的时空占用"
%   整体下发给后车。若逐采样点下发，60 s 的路径会产生约 300 条记录，
%   而 th_ban_filter 是逐条比对，代价过高；故这里把【同一单元上相邻的时刻】
%   合并为连续时间窗，记录数降到与"路径覆盖的单元数"同量级（几十条）。
%
%   ★ 2026-10-08 新增 margin：冲突判据与禁入判据的口径对齐
%     冲突（th_conflict）判的是【连续距离 ≤ d_safe】，而本函数的窗口是
%     【该车精确经过该单元的时间区间】。两车在同一单元上一前一后经过
%     （如车 A 在 10.0~10.5 s、车 B 在 10.6 s）时窗口不重叠 —— ban 判为
%     "不违反"，可两车的实际间距可能远小于 d_safe。实测表现：LOW 档贪心
%     规划的车队总能耗与冲突数与逐车独立规划【逐位相同】，即 ban 完全没起作用。
%     取 margin = d_safe / v_max（= 0.5 s）把窗口向两侧扩到"距离判据"的
%     时间等价宽度：后车只要在"前车离开该单元 ± 0.5 s"内进入，就被判违反。
%     默认 margin = 0 时行为与旧版逐位一致。
%
% 输入
%   occ    th_occ() 输出
%   dt     时间片长度（s）；间隔 ≤ 2*dt 的时刻视为连续
%   margin 时间窗膨胀量（s），默认 0
%
% 输出
%   b      1×K 结构体数组，字段 cell / t1 / t2（th_ban_filter 格式）

    b = struct('cell', {}, 't1', {}, 't2', {});
    if isempty(occ) || ~isfield(occ,'lin') || isempty(occ.lin), return; end
    if nargin < 2 || isempty(dt), dt = 0.2; end
    if nargin < 3 || isempty(margin), margin = 0; end

    u = unique(occ.lin(:))';
    for k = u
        tk = sort(occ.t(occ.lin == k));
        if isempty(tk), continue; end
        s = tk(1);  prev = tk(1);
        for q = 2:numel(tk)
            if tk(q) - prev > 2*dt + 1e-9
                b(end+1) = struct('cell', k, 't1', max(0, s - margin), ...
                                  't2', prev + margin); %#ok<AGROW>
                s = tk(q);
            end
            prev = tk(q);
        end
        b(end+1) = struct('cell', k, 't1', max(0, s - margin), ...
                          't2', prev + margin); %#ok<AGROW>
    end
end
