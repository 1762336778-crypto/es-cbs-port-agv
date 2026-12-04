function r = th_hold(r, t_hold, dt_hold)
% TH_HOLD  在指定时刻施加一次"停等"（路径不变，时间轴插入停顿）
%
%   语义（正文 §4.3.3 ① 让行）：车辆行至 t_hold 时刻所处的位置后停住 dt_hold，
%   此后各点顺延。实现方式是在轨迹中【插入一个同位置的停顿点】：
%     ... (t_hold, P) ...  →  ... (t_hold, P), (t_hold+dt_hold, P), ...
%   这样按绝对时刻重采样（th_occ 的 interp1）时，[t_hold, t_hold+dt_hold]
%   区间内位置恒为 P —— 是真正的"停住"。
%
%   ★ 反面做法（曾用、已废）：只给 ttrace 里 >= t_hold 的点加 dt_hold、位置不动。
%     那样重采样会在"延迟跳变"两端做线性插值，车变成以极慢速度【爬行】，
%     冲突时刻与位置几乎不变，让行完全无效，还会沿途蹭出新的冲突。
%
% 输入
%   r       th_astar 返回结构（需含 xy 与 ttrace）
%   t_hold  停等起始时刻（s，绝对时刻）
%   dt_hold 停等时长（s）
%
% 输出
%   r       修改后的结构（ttrace 与 xy 同步插入停顿点；其余字段不再回填）

    if ~isfield(r,'ttrace') || isempty(r.ttrace), return; end
    if dt_hold <= 0, return; end

    t = r.ttrace(:);  xy = r.xy;
    if numel(t) ~= size(xy,1) || numel(t) < 2, return; end

    if t_hold <= t(1) + 1e-9
        % 起点等待：车辆尚未出发，整条时间轴后移（位置序列不变，等价于晚出发）
        tnew  = t + dt_hold;
        xynew = xy;
    else
        % 途中停等：在停等点插入一个【同位置】的停顿点，其后各点顺延
        k = find(t >= t_hold - 1e-9, 1);
        if isempty(k), k = numel(t); end
        tnew  = [t(1:k);  t(k) + dt_hold;  t(k+1:end) + dt_hold];
        xynew = [xy(1:k,:); xy(k,:);       xy(k+1:end,:)       ];
    end

    r.ttrace = tnew;
    r.xy     = xynew;
    if isfield(r,'T_total'), r.T_total = r.T_total + dt_hold; end
end
