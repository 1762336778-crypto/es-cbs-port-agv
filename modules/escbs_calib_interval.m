function T = escbs_calib_interval(cfg, map, scen, Rgrid, opt)
% ESCBS_CALIB_INTERVAL  优先级更新间隔（重启轮数 R）的离线实测标定
%
% ★ 这是替代 PSO 代理的那一步（对应 R7-6 ③④：式(45)(46) 的 N 依赖假设应实测验证；
%   N 只有 50 个候选整数值，直接枚举基线也有助于确立 PSO 的收益）。
%
% 做法：对每个候选 R，在标定场景上【真实跑一遍规划】，记录
%       E_obj（目标）、E_phys（物理能耗，用于论文报告）、T_sum / makespan（时间）、
%       求解耗时、展开节点数、让行次数。
%       再按 f = E_obj + E_yield + w_T·T_sum 选 R*。
% 输出表格可直接进论文（"间隔标定"一节）。
%
% 输入
%   scen   标定场景：结构体或结构体数组，字段 .fleet（必需）、.t0（可选）、.name（可选）
%          也可直接传 tide_*.mat 里的 t
%   Rgrid  候选重启数，缺省 cfg.escbs.R_grid
%   opt    透传 th_cbs / escbs_solve
%
% 输出
%   T      结构体数组：.scenario .R .success .E_total .E_phys .T_sum .makespan
%          .nodes .n_yield .time .f

    if nargin < 4 || isempty(Rgrid), Rgrid = cfg.escbs.R_grid; end
    if nargin < 5, opt = struct(); end
    if ~isfield(opt,'max_time') || isempty(opt.max_time), opt.max_time = cfg.cbs.max_time; end
    if ~isfield(opt,'w_T') || isempty(opt.w_T), opt.w_T = cfg.cbs.w_T; end

    if ~iscell(scen), scen = num2cell(scen); end
    T = struct('scenario',{}, 'R',{}, 'success',{}, 'E_total',{}, 'E_phys',{}, ...
               'T_sum',{}, 'makespan',{}, 'nodes',{}, 'n_yield',{}, 'time',{}, 'f',{});

    for s = 1:numel(scen)
        sc = scen{s};
        if isfield(sc,'name'), nm = sc.name; else, nm = sprintf('S%d', s); end
        t0 = zeros(1, numel(sc.fleet));
        if isfield(sc,'t0') && ~isempty(sc.t0), t0 = sc.t0; end
        o = opt;  o.t0 = t0;

        fprintf('=== 标定场景 %s（N=%d 台）===\n', nm, numel(sc.fleet));
        for R = Rgrid
            o.R = R;
            r = escbs_solve(cfg, map, sc.fleet, o);
            f = inf;
            if r.success, f = r.E_total + r.E_yield + o.w_T * r.T_sum; end
            T(end+1) = struct('scenario', nm, 'R', R, 'success', r.success, ...
                              'E_total', r.E_total, 'E_phys', r.E_phys, ...
                              'T_sum', r.T_sum, 'makespan', r.makespan, ...
                              'nodes', r.nodes, 'n_yield', r.n_yield, ...
                              'time', r.time, 'f', f); %#ok<AGROW>
            fprintf('  R=%3d | ok=%d | E_obj=%9.3f MJ | E_phys=%9.3f MJ | T_sum=%7.1f s | nodes=%4d | %6.1f s\n', ...
                    R, r.success, r.E_total/1e6, r.E_phys/1e6, r.T_sum, r.nodes, r.time);
        end
    end

    % ---- 选 R*：各场景分别取 f 最小者；总推荐 = 各场景 R* 的中位数（对场景不敏感才成立）----
    names = unique({T.scenario});
    fprintf('\n--- 标定结论 ---\n');
    rbest = [];
    for i = 1:numel(names)
        idx = find(strcmp({T.scenario}, names{i}) & [T.success]);
        if isempty(idx), fprintf('%s：无可行解\n', names{i}); continue; end
        [~, j] = min([T(idx).f]);
        Rb = T(idx(j)).R;  rbest(end+1) = Rb; %#ok<AGROW>
        fprintf('%s：R* = %d（f = %.4g）\n', names{i}, Rb, T(idx(j)).f);
    end
    if ~isempty(rbest)
        fprintf('推荐 R* = %d（各场景中位数）\n', round(median(rbest)));
    end
end
