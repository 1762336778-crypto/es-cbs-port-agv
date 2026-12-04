function [p, Q, det] = th_priority(cfg, fleet, opt)
% TH_PRIORITY  DPCR 动态优先级计算（正文 §4.2.2；算法 4-1；式(4-9)~(4-13)）
%
%   四要素：载荷 l（式4-9）、电量 b（式4-10）、进度 d（式4-11）、紧急度 u = l·b（式4-12）
%   加权函数：p = w_l·l + w_b·b + w_d·d + w_u·u（式4-13），Σw = 1
%
%   载荷要素一律采用 §3.5.3 的【实测】能耗因子 γ̂（1.00 / 2.99 / 5.67），
%   不使用理论外推 m·m_f（1.000 / 3.106 / 6.044）——实测偏低 3.9% / 6.3%，
%   理论值会高估满载车代价、过度倾向"让满载车直行"（见正文 4.2.1 节）。
%
% 输入
%   cfg   : th_config() 配置（本函数读 cfg.dpcr.*）
%   fleet : 1×N 结构体数组，字段 S(0/1/2)、SOC(0~1)、d_rem(m)、d_tot(m)
%   opt   : 可选覆盖（敏感性实验用）：.w .gamma .SOC_hi .SOC_lo
%
% 输出
%   p   : 1×N 优先级（越大越应保持原路径）
%   Q   : 1×N 降序队列（车辆索引）
%   det : 分项明细（l/b/d/u/w/S/SOC/d_rem/d_tot/key），供核查与出表

    if nargin < 3, opt = struct(); end
    if ~isfield(opt,'w'),      opt.w      = cfg.dpcr.w;      end
    if ~isfield(opt,'gamma'),  opt.gamma  = cfg.dpcr.gamma;  end
    if ~isfield(opt,'SOC_hi'), opt.SOC_hi = cfg.dpcr.SOC_hi; end
    if ~isfield(opt,'SOC_lo'), opt.SOC_lo = cfg.dpcr.SOC_lo; end

    N   = numel(fleet);
    S   = reshape([fleet.S],     1, N);
    SOC = reshape([fleet.SOC],   1, N);
    dr  = reshape([fleet.d_rem], 1, N);
    dt  = reshape([fleet.d_tot], 1, N);
    dt(dt <= 0) = eps;                      % 起终点重合保护

    g = opt.gamma(:)';
    l = (g(S+1) - g(1)) / (g(3) - g(1));                                  % 式(4-9)
    b = min(max((opt.SOC_hi - SOC) / (opt.SOC_hi - opt.SOC_lo), 0), 1);   % 式(4-10)
    d = 1 - dr ./ dt;                                                     % 式(4-11)
    u = l .* b;                                                           % 式(4-12)
    w = opt.w(:)' / sum(opt.w);
    p = w(1)*l + w(2)*b + w(3)*d + w(4)*u;                                % 式(4-13)

    % 降序队列；并列打破（§4.2.2(6)③）：载荷降序 → 剩余距离升序 → 编号升序
    key = [-p(:), -S(:), dr(:), (1:N)'];
    [~, Q] = sortrows(key, [1 2 3 4]);
    Q = Q(:)';

    det = struct('l', l, 'b', b, 'd', d, 'u', u, 'w', w, ...
                 'S', S, 'SOC', SOC, 'd_rem', dr, 'd_tot', dt, 'key', key);
end
