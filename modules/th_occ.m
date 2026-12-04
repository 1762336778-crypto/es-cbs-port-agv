function occ = th_occ(cfg, map, r, dt)
% TH_OCC  单车的时空占用序列（正文 §4.3.1(1)，式4-14）
%
%   把 th_astar 的结果按等时间片重采样，得到"第几秒在哪个格"的序列：
%     .t    采样时刻（s，自 0 起，步长 dt）
%     .x .y 世界坐标（线性插值；原地转向期间保持不变）
%     .r .c 单元行列；.lin 线性索引（lin = r + (c-1)*NR，与 th_astar 同口径）
%     .ux .uy 行进方向单位向量（静止处为 0，跟驰判定据此排除静止车）
%
%   ★ 原地转向基元期间位置不变而时间照走，因此必须按 ttrace 重采样，
%     无法由 vtrace 反推（反推会得到 0 秒，而该基元最长要 6.28 s）。
%
% 输入
%   cfg, map   配置与地图
%   r          th_astar 返回结构（需含 xy / ttrace / success）
%   dt         时间片长度（s），缺省 cfg.cbs.dt
%
% 输出
%   occ        占用序列结构体；路径无效或结构不全时返回空结构

    if nargin < 4 || isempty(dt), dt = cfg.cbs.dt; end
    occ = struct('t', [], 'x', [], 'y', [], 'r', [], 'c', [], 'lin', [], 'ux', [], 'uy', []);
    if ~isstruct(r) || ~isfield(r,'success') || ~r.success, return; end
    if ~isfield(r,'ttrace') || isempty(r.ttrace), return; end
    t = r.ttrace(:);  xy = r.xy;
    if numel(t) ~= size(xy,1) || numel(t) < 2, return; end
    % 基元衔接处 ttrace 会重合（前一基元末点 = 后一基元首点），而 interp1 要求 X 严格唯一
    keep = [true; diff(t) > 1e-9];
    t = t(keep);  xy = xy(keep,:);
    if numel(t) < 2, return; end

    ts = (0:dt:t(end))';
    xs = interp1(t, xy(:,1), ts, 'linear', 'extrap');
    ys = interp1(t, xy(:,2), ts, 'linear', 'extrap');

    d = map.d;
    rs = min(max(round(ys/d), 1), map.NR);
    cs = min(max(round(xs/d), 1), map.NC);
    lin = (cs-1)*map.NR + rs;

    % 出发前的位置统一置 NaN：让行可能造成"晚出发"（t(1) > 0），此时该车尚未存在于
    % 路网上，不应参与任何冲突判定（NaN 会让所有比较自动为 false）。
    % 注意 MATLAB 的 min/max 会忽略 NaN，故必须在算出 rs/cs/lin 之后再置，
    % 否则会被钳到边界值 1，反而落到地图角落里。
    if t(1) > 1e-9
        pre = ts < t(1) - 1e-9;
        xs(pre) = NaN;  ys(pre) = NaN;
        rs(pre) = NaN;  cs(pre) = NaN;  lin(pre) = NaN;
    end

    ux = zeros(numel(ts),1);  uy = zeros(numel(ts),1);
    dx = [diff(xs); 0];  dy = [diff(ys); 0];
    mg = hypot(dx, dy);
    mv = mg > 1e-9;
    ux(mv) = dx(mv) ./ mg(mv);
    uy(mv) = dy(mv) ./ mg(mv);

    occ.t = ts;  occ.x = xs;  occ.y = ys;
    occ.r = rs;  occ.c = cs;  occ.lin = lin;
    occ.ux = ux;  occ.uy = uy;
end
