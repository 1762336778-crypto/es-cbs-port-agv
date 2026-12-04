function run_pso_calib_answer(tag)
% RUN_PSO_CALIB_ANSWER  任务 2：PSO 解析代理选点 vs 穷举实测选点（答 R8-8）
%
%   1) 复现原稿式 (43)-(46) 的解析代理（escbs_pso_compare.m 内部原样复现），得 N*；
%   2) 在标定实例上对 R ∈ cfg.escbs.R_grid 逐档【真跑一遍完整算法】，按 f 排序得 R*；
%      完整算法 = escbs_solve_dir（th_cbs_st_dir + d_cross = 9.0，最终口径）。
%      说明：escbs_calib_interval.m 硬绑 escbs_solve -> th_cbs -> th_cbs_st（旧判据 + 截断
%      低层），且它读取的 r.E_yield / r.T_sum 在 th_cbs_st* 的返回结构里根本不存在
%      （见本脚本第 0 步的实调用证据），属从未跑通的死代码。本脚本用同结构表复刻其
%      扫档逻辑与 f 定义，口径换到最终口径。
%   3) 对照 N* 与 R*、目标劣化百分比、算力比。
%
% 输出 runs\pso_cmp.mat / runs\pso_cmp.log

if nargin < 1 || isempty(tag), tag = 'main'; end

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');
if ~exist(rd, 'dir'), mkdir(rd); end
flog = fullfile(rd, sprintf('pso_cmp_%s.log', tag));
if exist(flog, 'file'), delete(flog); end

cfg = th_config();
cfg.cbs.d_cross = 9.0;
assert(abs(cfg.cbs.d_cross - 9.0) < 1e-12, 'd_cross 必须为 9.0 m');
assert(cfg.cbs.max_nodes == 2000, 'max_nodes 必须为 2000');
assert(cfg.cbs.w_T == 0, 'w_T 必须为 0');

MAXT  = 120;
RGRID = cfg.escbs.R_grid;
SEEDC = 7;
map   = th_port_map(cfg, SEEDC);
CELLS = {'low', 4; 'mid', 8; 'low', 12};

wlog(flog, '=== PSO 代理 vs 穷举实测（R8-8）===\n');
wlog(flog, '标定地图 seed=%d；planner=th_cbs_st_dir；d_cross=%.1f；低层=th_astar_grid_exact\n', ...
      SEEDC, cfg.cbs.d_cross);
wlog(flog, 'R 网格 = %s；单次 restart 预算 max_time=%d s / max_nodes=%d\n\n', ...
      mat2str(RGRID), MAXT, cfg.cbs.max_nodes);

OUT = struct('cfg_d_cross', cfg.cbs.d_cross, 'Rgrid', RGRID, 'seed', SEEDC);

% ============ 0) escbs_calib_interval.m 的直接调用证据（预期抛错）============
wlog(flog, '[0] 直接调用 escbs_calib_interval.m（原样，R=[1 2]，low4）...\n');
OUT.calib_broken = '';
try
    cfg0 = cfg;  cfg0.cbs = rmfield(cfg0.cbs, 'd_cross');
    tide0 = th_tide_gen(cfg0, map, 'low', 4, struct('spreadSrc', true));
    scen0 = struct('fleet', tide0.fleet, 't0', tide0.t0, 'name', 'low4');
    escbs_calib_interval(cfg0, map, scen0, [1 2], struct('max_time', MAXT));
    OUT.calib_broken = 'NO_ERROR';
catch err
    OUT.calib_broken = sprintf('%s | %s', err.identifier, err.message);
end
wlog(flog, '    结果：%s\n\n', OUT.calib_broken);

% ============ 1) 包装器等价校验：escbs_solve_dir(R=1) vs th_cbs_st_dir ============
wlog(flog, '[1] 等价校验（mid8, d_cross=9.0）：th_cbs_st_dir(escbs) vs escbs_solve_dir(R=1)\n');
tideV = th_tide_gen(cfg, map, 'mid', 8, struct('spreadSrc', true));
rA = th_cbs_st_dir(cfg, map, tideV.fleet, struct('mode','escbs','t0',tideV.t0,'max_time',MAXT));
rB = escbs_solve_dir(cfg, map, tideV.fleet, struct('R',1,'t0',tideV.t0,'max_time',MAXT));
OUT.eq_diff_E    = rB.E_total - rA.E_total;
OUT.eq_diff_Ep   = rB.E_phys  - rA.E_phys;
OUT.eq_diff_ok   = double(rB.success) - double(rA.success);
OUT.eq_diff_node = rB.nodes - rA.nodes;
wlog(flog, '    E_obj %.6f vs %.6f（差 %.3e J）；E_phys %.6f vs %.6f（差 %.3e J）；ok %d/%d；nodes %d/%d\n', ...
      rA.E_total, rB.E_total, OUT.eq_diff_E, rA.E_phys, rB.E_phys, OUT.eq_diff_Ep, ...
      rA.success, rB.success, rA.nodes, rB.nodes);
wlog(flog, '    外部锚（runs/dir_t01.log, seed7 mid8 escbs）：E_phys = 17.277 MJ, nodes = 11\n\n');

% ============ 2) 逐工况穷举 R ============
TAB = struct('scenario',{}, 'R',{}, 'success',{}, 'E_total',{}, 'E_phys',{}, ...
             'T_sum',{}, 'makespan',{}, 'nodes',{}, 'n_yield',{}, 'time',{}, 'f',{}, ...
             'flat',{}, 'restart_E',{}, 'time_tot',{});
SC  = struct();

for c = 1:size(CELLS,1)
    lv = CELLS{c,1};  N = CELLS{c,2};
    nm = sprintf('%s%d', lv, N);
    tide = th_tide_gen(cfg, map, lv, N, struct('spreadSrc', true));
    wlog(flog, '=== 工况 %s（N=%d）===\n', nm, N);
    wlog(flog, '   R=  ok  E_obj/MJ   E_phys/MJ   T_sum   makespan  nodes  yld   t/s      f/MJ    flat  restart_E/MJ\n');

    rows = struct('scenario',{}, 'R',{}, 'success',{}, 'E_total',{}, 'E_phys',{}, ...
                  'T_sum',{}, 'makespan',{}, 'nodes',{}, 'n_yield',{}, 'time',{}, 'f',{}, ...
                  'flat',{}, 'restart_E',{}, 'time_tot',{});
    for R = RGRID
        t0c = tic;
        r = escbs_solve_dir(cfg, map, tide.fleet, struct('R', R, 't0', tide.t0, 'max_time', MAXT));
        if r.success, f = r.E_total + cfg.cbs.w_T * r.T_total; else, f = inf; end
        % restart 之间是否逐位相同（判别 restart 是否真的换了解）
        flat = true;  rE = [];
        if r.success && numel(r.log) > 1
            rE = [r.log.E_total] / 1e6;
            for k = 2:numel(r.log)
                if abs(r.log(k).E_total - r.log(1).E_total) > 1e-9 || ...
                   abs(r.log(k).E_phys  - r.log(1).E_phys ) > 1e-9 || ...
                   abs(r.log(k).nodes    - r.log(1).nodes  ) > 1e-9 || ...
                   r.log(k).n_yield ~= r.log(1).n_yield
                    flat = false; break;
                end
            end
        end
        rows(end+1) = struct('scenario', nm, 'R', R, 'success', r.success, ...
                             'E_total', r.E_total, 'E_phys', r.E_phys, ...
                             'T_sum', r.T_total, 'makespan', r.makespan, ...
                             'nodes', r.nodes, 'n_yield', r.n_yield, ...
                             'time', r.time, 'time_tot', r.time_restart, 'f', f, 'flat', flat, ...
                             'restart_E', rE); %#ok<AGROW>
        wlog(flog, '  %2d  %2d  %10.4f  %10.4f  %7.1f  %8.2f  %5d  %3d  %7.2f  %9.4f  %2d   %s\n', ...
              R, r.success, r.E_total/1e6, r.E_phys/1e6, r.T_total, r.makespan, ...
              r.nodes, r.n_yield, r.time, f/1e6, flat, ...
              mat2str2([r.log.E_total]/1e6));
    end
    ok = [rows.success];  ff = [rows.f];
    SC(c).name = nm;  SC(c).N = N;
    SC(c).ok = ok;  SC(c).f = ff;  SC(c).time = [rows.time];  SC(c).time_tot = [rows.time_tot];
    SC(c).nodes = [rows.nodes];  SC(c).E = [rows.E_phys];
    uniq = numel(unique(round([rows.E_total]*1e3)));
    SC(c).unique_solutions = uniq;
    if any(ok)
        [~, jb] = min(ff);
        SC(c).R_star = rows(jb).R;  SC(c).f_star = rows(jb).f;
        SC(c).E_star = rows(jb).E_phys;
    else
        SC(c).R_star = NaN;  SC(c).f_star = inf;  SC(c).E_star = NaN;
    end
    SC(c).t_min = min([rows(ok).time]);  SC(c).t_max = max([rows(ok).time]);
    SC(c).tt_min = min([rows(ok).time_tot]);  SC(c).tt_max = max([rows(ok).time_tot]);
    wlog(flog, '  → 不同 E_obj 组合数 = %d / %d 档；R* = %d；f* = %.6f MJ；耗时 %.1f→%.1f s\n\n', ...
          uniq, numel(RGRID), SC(c).R_star, SC(c).f_star/1e6, SC(c).t_min, SC(c).t_max);
    TAB = [TAB, rows]; %#ok<AGROW>
end
OUT.TAB = TAB;  OUT.SC = SC;
% 先落盘：后面代理部分即便出错，实测曲线也不能丢
save(fullfile(rd, sprintf('pso_cmp_%s.mat', tag)), 'OUT', 'TAB', 'SC', 'RGRID');

% ============ 3) 代理选点（原稿式 43-46）============
wlog(flog, '=== 代理（式 43-46，escbs_pso_compare.m 原样复现）===\n');
% ★ escbs_pso_compare.m 第 40 行读 map.slope / map.obstacle，而 th_port_map 产出的 map
%   只有 slope_lon / slope_lat / obstacle —— 该模块同样从未在真实地图结构上跑通过。
%   这里按式 (45) 的 F_g = m·g·sinθ 用 |slope_lon| 补齐（纵向坡度），并另报一版
%   用 hypot(slope_lon,slope_lat)（坡度模）的结果，说明代理选点对坡度口径也敏感。
mapP = map;  mapP.slope = abs(map.slope_lon);
mapQ = map;  mapQ.slope = hypot(map.slope_lon, map.slope_lat);
wlog(flog, '    [注入] map.slope := |slope_lon|（主） / hypot(slope_lon,slope_lat)（副）\n');
tide4  = th_tide_gen(cfg, map, 'low', 4,  struct('spreadSrc', true));
tide8  = th_tide_gen(cfg, map, 'mid', 8,  struct('spreadSrc', true));
tide12 = th_tide_gen(cfg, map, 'low', 12, struct('spreadSrc', true));
FLEETSET = struct('low4', tide4.fleet, 'mid8', tide8.fleet, 'low12', tide12.fleet);

pcfg = [struct('name','module-default','nP',30,'nIter',60); ...
        struct('name','paper-TableA4','nP',15,'nIter',25)];
PSO = struct('param',{}, 'scenario',{}, 'N_pso',{}, 'N_meas',{}, 'dev',{}, ...
             'f_pso',{}, 'f_meas',{}, 'f_at_pso',{}, 'E_dev_pct',{}, 'R_eval',{}, 'slope_src',{});
SLOPE_SRC = {'lon','grad'};
MAPSET = {mapP, mapQ};
for isl = 1:2
    mp = MAPSET{isl};
    for ip = 1:numel(pcfg)
        for c = 1:size(CELLS,1)
            nm = SC(c).name;
            tb = TAB(strcmp({TAB.scenario}, nm));
            o = struct('nP', pcfg(ip).nP, 'nIter', pcfg(ip).nIter, 'nMin', 1, 'nMax', 50);
            try
                evalc('o1 = escbs_pso_compare(cfg, mp, FLEETSET.(nm), tb, o);');
            catch err
                wlog(flog, '  [FAIL] %s / %s / %s : %s\n', SLOPE_SRC{isl}, pcfg(ip).name, nm, err.message);
                continue;
            end
            PSO(end+1) = struct('param', pcfg(ip).name, 'scenario', nm, 'N_pso', o1.N_pso, ...
                                'N_meas', o1.N_meas, 'dev', o1.dev, 'f_pso', o1.f_pso, ...
                                'f_meas', o1.f_meas, 'f_at_pso', o1.f_at_pso, ...
                                'E_dev_pct', o1.E_dev_pct, 'R_eval', o1.R_eval, ...
                                'slope_src', SLOPE_SRC{isl}); %#ok<AGROW>
            wlog(flog, '  [%s|%-13s] %-6s N*=%2d  R*=%2d  偏差=%6.1f%%  f(N*)=%.6f  f(R*)=%.6f  在N*处劣化=%+8.4f%%\n', ...
                  SLOPE_SRC{isl}, pcfg(ip).name, nm, o1.N_pso, o1.N_meas, 100*o1.dev, ...
                  o1.f_pso, o1.f_meas, o1.E_dev_pct);
        end
    end
end
OUT.PSO = PSO;

% ============ 4) 代理曲线（逐字复刻式 45-46，仅取曲线值）============
avg_slope = mean(abs(map.slope_lon(~map.obstacle)));
CUR = zeros(50,2);
for n = 1:50
    CUR(n,:) = [n, surrogate_f(cfg, FLEETSET.low4, avg_slope, n)];
end
[~, imin] = min(CUR(:,2));
OUT.CUR = CUR;  OUT.Nproxy_argmin = CUR(imin,1);  OUT.fproxy_min = CUR(imin,2);
OUT.avg_slope = avg_slope;
% 自校验：曲线在 N* 处必须与 escbs_pso_compare 的 f_pso 逐位相同
iref = find(strcmp({PSO.slope_src},'lon') & strcmp({PSO.param},'module-default') & strcmp({PSO.scenario},'low4'), 1);
chk = abs(surrogate_f(cfg, FLEETSET.low4, avg_slope, PSO(iref).N_pso) - PSO(iref).f_pso);
OUT.surrogate_selfcheck = chk;
wlog(flog, '\n[4] 代理曲线自校验：|曲线(N*=%d) - escbs_pso_compare.f_pso| = %.3e\n', PSO(iref).N_pso, chk);
wlog(flog, '    avg_slope = %.6e；N∈[1,50] 全扫描 argmin = N=%d（f=%.6f）；PSO 返回 N*=%d\n', ...
      avg_slope, OUT.Nproxy_argmin, OUT.fproxy_min, PSO(iref).N_pso);
wlog(flog, '    代理曲线（N=1..50）: %s\n', mat2str2(CUR(:,2)', 4));

save(fullfile(rd, sprintf('pso_cmp_%s.mat', tag)), 'OUT', 'TAB', 'SC', 'PSO', 'CUR', 'RGRID');
wlog(flog, 'PSO_CMP_DONE\n');
end

% ---------------------------------------------------------------
function f = surrogate_f(cfg, fleet, avg_slope, n)
% 逐字复刻 escbs_pso_compare.m 局部函数 surrogate()（式 45-46 的实现），仅取曲线值
    g = cfg.agv.g;  d = cfg.map.cell_size;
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
    f = 0.5*cc + 0.5*te*100;
end

function s = mat2str2(v, nd)
if nargin < 2, nd = 4; end
v = v(:)';
s = strjoin(arrayfun(@(x) sprintf(['%.' num2str(nd) 'f'], x), v, 'UniformOutput', false), ' ');
s = ['[' s ']'];
end

function wlog(flog, varargin)
fid = fopen(flog, 'a', 'n', 'UTF-8');
if fid > 0
    fprintf(fid, varargin{:});
    fclose(fid);
end
end
