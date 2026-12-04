function res = th_cbs(cfg, map, fleet, opt)
% TH_CBS  小论文版统一入口（v1.2，2026-11-14）
%
% ★ 基座 = 大论文【时空基座版】(th_cbs_st.m)，不是 4.5.2 那套路径级老版。
%   判据（大论文自带日志 实验\results\）：
%     main_grid.log   low N=4  cbs/icbs/escbs  nodes=2
%     std_sweep3.log  high N=10 cbs nodes=3001、icbs nodes=3001
%     rerun_ch4.log   low N=4  cbs nodes=24、icbs nodes=37
%   → 时空基座的约束树【真的展开】，路径级老版才恒为 1。
%
% ★ 小论文在原基座上只做四类改动（全部对应审稿意见，不改算法骨架）：
%   ① 再生制动符号修正（R7-2 / R8-6）        —— th_cost / th_cost_batch / th_path_energy
%   ② 物理能量与惩罚分离（R7-5 / R4-2）        —— E_phys / E_pen
%   ③ 同代价基线（R2 / R3 / R7-7）            —— 全部方法共用 UTEC + 安全判据 + 降级
%   ④ 优先级偏置改用 ΔE_ref 归一（避免压死目标项）；PSO 移除，改离线标定
%
% 模式
%   'indep' 'greedy' 'pbs'            基线
%   'cbs'   对称分支（无让行）
%   'icbs'  CBS + bypass（无让行）
%   'escbs' 本文：CBS + 让行算子 + 优先级偏置
%   'escbs_noyield' / 'escbs_nobias' / 'escbs_lowside'   消融
%
% 低层选择（opt.low）
%   'grid'  网格 4 邻域 + 等待，目标 t + λ·E（默认；实测 0.1~5 s/次）
%   'prim'  运动基元时空 A*（物理最真，但 132×120 图单车 90 s 不收敛，仅供小图）
%
% 让行开放（opt.allowYield）：默认按模式；置 true 可把让行开放给任意方法（同基座对齐臂）

    if nargin < 4, opt = struct(); end
    if ~isfield(opt,'mode') || isempty(opt.mode), opt.mode = 'escbs'; end
    if ~isfield(opt,'low')  || isempty(opt.low),  opt.low  = 'grid';  end

    m = lower(opt.mode);
    o = opt;

    % ---- 消融模式映射到 escbs + 开关 ----
    switch m
        case 'escbs_noyield'
            o.mode = 'escbs';  o.allowYield = false;  o.useBias = true;
        case 'escbs_nobias'
            o.mode = 'escbs';  o.allowYield = true;   o.useBias = false;
        case 'escbs_lowside'
            o.mode = 'escbs';  o.allowYield = true;   o.useBias = true;  o.branch = 'lowside';
        otherwise
            o.mode = m;
    end

    res = th_cbs_st(cfg, map, fleet, o);
    res.mode = m;
    res.low  = opt.low;
end
