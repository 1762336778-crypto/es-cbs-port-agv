function out = escbs_pso_compare(cfg, map, fleet, calibTbl, opt)
% ESCBS_PSO_COMPARE  原稿 PSO 代理选点 vs 实测枚举选点 的对照实验
%
% ★ 用途（对应 R8-8「确立 PSO 的收益」/ R7-6「代理依赖应实测验证」）
%   本函数【刻意原样复现】原稿 pso_optimize_n.m 的解析适应度，用它选出 N*_PSO，
%   再与 escbs_calib_interval 的实测曲线对比，量化"代理选点偏离实测最优多少"。
%   结论若是"偏差显著"，移除 PSO 就有直接证据；若"偏差很小"，则须保留 PSO 并补论证。
%
% 代理公式（与 pso_optimize_n.m:32-46 一致，未作任何改进）：
%   Es_i = (mu_roll·m_i·g + |m_i·g·avg_slope|) · d / (eta_drive · 3.6e6)      [kWh/格]
%   En_i = Es_i · N · (1 + 0.01·N)
%   te   = Σ En_i  （另加低电量惩罚：battery<0.6 时 + En_i·(1-battery)·0.5）
%   cc   = 50 / N
%   f(N) = w_c·cc + w_e·te·100
%
% ★ 必须如实披露：该代理与"真实规划一次"完全无关——它不含冲突、不含约束树、
%   不含让行，只与地图平均坡度和车队质量有关。这正是审稿人要求验证的地方。
%
% 输入
%   calibTbl  escbs_calib_interval 的输出（实测曲线）
%   opt.wc/we 原稿权重（代码中未记录，按论文式复现，默认 0.5/0.5，须在论文中披露）
%   opt.nP/opt.nIter/opt.nMin/opt.nMax   PSO 参数（默认 30/60/1/50）
%
% 输出
%   out.N_pso       PSO 代理选出的 R
%   out.N_meas      实测最优 R（同一场景）
%   out.dev         |N_pso - N_meas| / N_meas
%   out.f_pso       代理适应度在 N_pso 处的值
%   out.E_dev_pct   在实测曲线上，N_pso 相对 N_meas 的目标劣化百分比

    if nargin < 5, opt = struct(); end
    if ~isfield(opt,'wc'),    opt.wc = 0.5;  end
    if ~isfield(opt,'we'),    opt.we = 0.5;  end
    if ~isfield(opt,'nP'),    opt.nP = 30;   end
    if ~isfield(opt,'nIter'), opt.nIter = 60; end
    if ~isfield(opt,'nMin'),  opt.nMin = 1;  end
    if ~isfield(opt,'nMax'),  opt.nMax = 50; end

    % ---- 1) 代理端：PSO 在解析适应度上搜索（毫秒级）----
    avg_slope = mean(abs(map.slope(~map.obstacle)));
    N_pso = pso_int(@(n) surrogate(n, cfg, fleet, avg_slope, opt), opt);

    % ---- 2) 实测端：在标定曲线上取最优 ----
    idx = find([calibTbl.success]);
    if isempty(idx), error('标定表无可行解，无法对比'); end
    [~, j] = min([calibTbl(idx).f]);
    N_meas = calibTbl(idx(j)).R;  f_meas = calibTbl(idx(j)).f;

    % ---- 3) 若 N_pso 未在实测曲线上出现，就近取一档并注明 ----
    k = find([calibTbl.R] == N_pso & [calibTbl.success], 1);
    if isempty(k)
        [~, kk] = min(abs([calibTbl.R] - N_pso));
        k = kk;
        fprintf('[PSO对照] N_pso=%d 不在实测网格内，就近取 R=%d 评估\n', N_pso, calibTbl(k).R);
    end
    f_at_pso = calibTbl(k).f;

    out = struct();
    out.N_pso      = N_pso;
    out.N_meas     = N_meas;
    out.R_eval     = calibTbl(k).R;
    out.dev        = abs(N_pso - N_meas) / max(N_meas, 1);
    out.f_pso      = surrogate(N_pso, cfg, fleet, avg_slope, opt);
    out.f_meas     = f_meas;
    out.f_at_pso   = f_at_pso;
    out.E_dev_pct  = 100 * (f_at_pso - f_meas) / max(abs(f_meas), eps);
    fprintf('[PSO对照] 代理选点 N*=%d，实测最优 R*=%d，相对偏差 %.1f%%，目标劣化 %.2f%%\n', ...
            N_pso, N_meas, 100*out.dev, out.E_dev_pct);
end

% ==================== 原稿解析适应度（原样复现）====================
function f = surrogate(n, cfg, fleet, avg_slope, opt)
    g = cfg.agv.g;  d = map_cell(cfg);
    cc = 50 / n;
    te = 0;
    for i = 1:numel(fleet)
        m  = cfg.agv.mass_empty + fleet(i).S * cfg.agv.mass_cont;
        Fr = cfg.agv.mu_roll * m * g;
        Fg = m * g * avg_slope;
        Es = (Fr + abs(Fg)) * d / (cfg.agv.eta_drive * 3.6e6);
        En = Es * n * (1 + 0.01*n);
        te = te + En;
        if isfield(fleet,'SOC') && fleet(i).SOC < 0.6
            te = te + En * (1 - fleet(i).SOC) * 0.5;
        end
    end
    f = opt.wc*cc + opt.we*te*100;
end

function d = map_cell(cfg)
    d = cfg.map.cell_size;
end

% ==================== 一维整数 PSO（原稿参数：rng(123)、惯性 0.9→0.4）====================
function best = pso_int(fitfun, opt)
    rng(123);                                    % 与原稿一致：固定种子，可复现
    np = opt.nP;  mi = opt.nIter;
    lo = opt.nMin;  hi = opt.nMax;
    w = 0.9;  c1 = 1.5;  c2 = 1.5;
    pos = lo + rand(np,1)*(hi-lo);
    vel = (rand(np,1)-0.5)*10;
    pb_pos = pos;  pb_val = inf(np,1);
    gb_pos = 25;   gb_val = Inf;
    for it = 1:mi
        for p = 1:np
            n = round(max(lo, min(hi, pos(p))));
            v = fitfun(n);
            if v < pb_val(p), pb_val(p) = v;  pb_pos(p) = pos(p); end
            if v < gb_val,    gb_val = v;     gb_pos = pos(p);    end
        end
        r1 = rand(np,1);  r2 = rand(np,1);
        vel = w*vel + c1*r1.*(pb_pos-pos) + c2*r2.*(gb_pos-pos);
        pos = max(lo, min(hi, pos+vel));
        w = max(0.4, w*0.99);
    end
    best = round(max(lo, min(hi, gb_pos)));
end
