function dE = th_yield_cost(cfg, S)
% TH_YIELD_COST  一次让行的起停动能差代价（§4.3.3 ②，口径同式(2-34)，按 κ_n 归一化）
%
%   dE = 0.5·m·v_max² / κ_n
%
% ★ 注意（审计 P1-1）：该式与等待时长无关。因此"让行多久"本身不进入能耗，
%   必须由目标函数的时间项 w_T·T_sum 来定价，否则 1 s 与 79 s 的让行在目标里同价。
%
% 输入  cfg、载荷状态 S（0/1/2）
% 输出  代价 (J)

    m  = cfg.agv.mass_empty + S * cfg.agv.mass_cont;
    dE = 0.5 * m * cfg.agv.v_max^2 / cfg.agv.kappa_n;
end
