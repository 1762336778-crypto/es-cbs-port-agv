function I = th_ban_prep(map, ban)
% TH_BAN_PREP  把禁入记录建成「按单元分桶」的 CSR 索引（纯性能优化，判定语义不变）
%
%   背景：th_ban_filter 原实现对每个候选基元的每个占用采样点线性扫描全部
%   禁入记录，单次节点扩展的复杂度是 O(n_prim × n_sample × K)。当禁入记录
%   来自多台已规划车辆的整体占用（贪心序列规划把前一阶段结果整体下发给后车）
%   时，K 与"路径覆盖单元数 × 时间窗数"同量级；一旦某台车在当前约束下
%   【根本不存在可行路径】，A* 会穷尽整个状态空间（NR×NC×na），此时
%   上述开销会把一次求解拖到数十分钟。
%
%   本函数把 1×K 的 (cell, t1, t2) 记录按 cell 排序并建立前缀指针：
%     ptr(c)+1 : ptr(c+1)  即单元 c 的全部禁入窗在 t1/t2 中的下标区间。
%   查询时只需 O(1) 定位 + O(该单元记录数) 比较。
%
%   ★ 一致性：单元线性索引口径与 th_astar / th_prim_occ 完全一致
%     （lin = (c-1)*NR + r）；时间窗判据仍为 t1-1e-9 <= t <= t2+1e-9。
%     本函数只改变"查找方式"，不改变"哪些 (cell,t) 被判为命中"。
%
%   与 th_ban_filter 的接口：th_ban_filter 既接受原始 1×K 结构体数组
%   （内部转调本函数），也接受本函数的输出（直接使用）。th_astar 在进入
%   搜索主循环前预处理一次，避免在每次节点扩展时重复建索引。
%
% 输入
%   map   th_port_map() 输出（用 NR/NC 确定桶数）
%   ban   1×K 结构体数组，字段 cell / t1 / t2；
%         或本函数的输出（已是标量结构体，则原样返回）
%
% 输出
%   I     标量结构体，字段：
%           .ptr    (nCell+1)×1   CSR 前缀指针
%           .t1      K×1           按 cell 排序后的窗起点
%           .t2      K×1           按 cell 排序后的窗终点
%           .nCell  桶数（= NR*NC）
%           .K      有效记录数

    % ---- 已经是预处理结构：原样返回（幂等，便于 th_astar 预先调用）----
    if isstruct(ban) && isscalar(ban) && isfield(ban, 'ptr')
        I = ban;  return;
    end

    nCell = map.NR * map.NC;
    I = struct('ptr', zeros(nCell + 1, 1), 't1', zeros(0,1), 't2', zeros(0,1), ...
               'nCell', nCell, 'K', 0);
    if isempty(ban), return; end

    cellv = double([ban.cell]);  cellv = cellv(:);
    t1v   = double([ban.t1]);    t1v   = t1v(:);
    t2v   = double([ban.t2]);    t2v   = t2v(:);
    if isempty(cellv), return; end

    % ---- 越界 / 非有限记录在索引中天然无法命中，直接剔除（与线性扫描等价）----
    keep = cellv >= 1 & cellv <= nCell & cellv == round(cellv) & ...
           isfinite(t1v) & isfinite(t2v);
    if ~all(keep)
        cellv = cellv(keep);  t1v = t1v(keep);  t2v = t2v(keep);
    end
    if isempty(cellv), return; end

    [cellS, ord] = sort(cellv);
    cnt = accumarray(cellS, 1, [nCell 1]);
    ptr = zeros(nCell + 1, 1);
    ptr(2:end) = cumsum(cnt);

    I.ptr = ptr;  I.t1 = t1v(ord);  I.t2 = t2v(ord);  I.K = numel(cellS);
end
