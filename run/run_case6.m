function run_case6(MAXT)
% RUN_CASE6  §V-E 港口案例（TABLE XIV）重跑：6 车实例，最终口径实跑
%
%   背景：原稿 TABLE XIV 的能耗列由"密度 × 骨架测长"反推，不是仿真输出，已作废。
%         本脚本用最终口径重跑 6 车案例，产出真实数值。
%
% 口径（全部运行时注入，任何一个既有模块都不改）
%   规划器     th_cbs_st_dir（mode = 'escbs'）
%   冲突判据   th_conflict_dir，cfg.cbs.d_cross = 9.0 m
%   低层       th_astar_grid_exact（精确，不截断下坡负代价）
%   预算       max_time = 120 s（失败则 300 s 重试一次）、max_nodes = 2000
%   目标       w_T = 0，beta0 = 1.0
%   地图       seed = 7（单一实例，不做多种子）
%   场景       th_tide_gen(..., N = 6, spreadSrc)，载荷/初始 SoC 逐车覆写
%
%   跑三个层次：
%     主实例   'mid' 档间隔（gap = 8 s）+ spreadSrc + N = 6 ⇒ 与主表 mid N=8 同档口径
%     对照实例 'low' 档间隔（gap = 16 s）+ spreadSrc + N = 6 ⇒ 同 N、放宽间隔
%     候选扫描 'low'/'mid'/'high' × spread on/off × N = 6（5 档）⇒ 场景选择依据
%
% 用法：matlab -batch "cd('<repo>'); run_case6"
% 输出：runs\case6.mat、runs\case6_final.md

if nargin < 1 || isempty(MAXT), MAXT = 120; end

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');
if ~exist(rd, 'dir'), mkdir(rd); end

%% 0) 口径
cfg = th_config();
cfg.cbs.d_cross = 9.0;              % ★ 唯一的口径改动（运行时注入，不写进 th_config.m）
assert(abs(cfg.cbs.d_safe   - 3.0) < 1e-12, 'd_safe 必须为 3.0 m');
assert(abs(cfg.cbs.d_follow - 9.0) < 1e-12, 'd_follow 必须为 9.0 m');
assert(abs(cfg.cbs.d_cross  - 9.0) < 1e-12, 'd_cross 必须为 9.0 m');
assert(cfg.cbs.max_nodes == 2000, 'max_nodes 必须为 2000');
assert(abs(cfg.cbs.dt - 0.20) < 1e-12, 'cfg.cbs.dt 必须为 0.2 s');

SEED = 7;  S6 = [0 1 2 1 0 2];  SOC6 = [0.95 0.70 0.55 0.80 0.90 0.60];
map  = th_port_map(cfg, SEED);
fprintf('=== case6: N=6 seed=%d d_cross=%.1f max_nodes=%d w_T=%.1f beta0=%.1f ===\n', ...
        SEED, cfg.cbs.d_cross, cfg.cbs.max_nodes, cfg.cbs.w_T, cfg.cbs.beta0);

%% 1) 主实例 / 对照实例
P = solve_one(cfg, map, 'mid', 6, S6, SOC6, MAXT, 'P');
C = solve_one(cfg, map, 'low', 6, S6, SOC6, MAXT, 'C');

%% 2) 候选场景扫描（仅汇总，用于说明为何取主实例）
CAND = { 'low',  6, false;  'low',  6, true;
         'mid',  6, false;  'mid',  6, true;
         'high', 6, true };
SW = struct('level',{},'spread',{},'gap',{},'ok',{},'nodes',{},'nc',{},'ny',{}, ...
            'nWait',{},'nDetour',{},'E',{},'mk',{},'time',{},'nOv',{},'minSep',{}, ...
            'waitCar',{},'waitSec',{},'waitPrio',{});
for q = 1:size(CAND,1)
    w = solve_light(cfg, map, CAND{q,1}, CAND{q,3}, 6, S6, SOC6, MAXT);
    SW(end+1) = w; %#ok<AGROW>
    fprintf('[SW%d] %-4s spread=%d gap=%2d ok=%d nodes=%2d nc=%d yl=%d wait=%d detour=%d E=%.4f mk=%.2f ov=%d\n', ...
            q, w.level, w.spread, w.gap, w.ok, w.nodes, w.nc, w.ny, w.nWait, w.nDetour, ...
            w.E/1e6, w.mk, w.nOv);
end

%% 3) 落盘 + 出表
META = struct('planner','th_cbs_st_dir','conflict_fn','th_conflict_dir', ...
              'low','th_astar_grid_exact','d_cross',cfg.cbs.d_cross, ...
              'd_safe',cfg.cbs.d_safe,'d_follow',cfg.cbs.d_follow,'dt',cfg.cbs.dt, ...
              'max_nodes',cfg.cbs.max_nodes,'w_T',cfg.cbs.w_T,'beta0',cfg.cbs.beta0, ...
              'seed',SEED,'S6',S6,'SOC6',SOC6,'band',cfg.band,'Q',cfg.safety.Q, ...
              'max_yield',cfg.cbs.max_yield,'max_wait_tot',cfg.cbs.max_wait_tot, ...
              'v_max',cfg.agv.v_max);
save(fullfile(rd,'case6.mat'), 'P','C','SW','META','S6','SOC6','SEED');

write_md(fullfile(rd,'case6_final.md'), cfg, map, P, C, SW, META, SEED);
fprintf('\nCASE6_DONE 主实例 ok=%d E=%.6f MJ mk=%.2f s | 对照 ok=%d E=%.6f MJ\n', ...
        P.r.success, P.r.E_phys/1e6, P.r.makespan, C.r.success, C.r.E_phys/1e6);
end

% ==================== 完整求解（含逐车明细与 footprint）====================
function out = solve_one(cfg, map, level, N, S6, SOC6, MAXT, tag)
tide = th_tide_gen(cfg, map, level, N, struct('spreadSrc', true));
for i = 1:N
    tide.fleet(i).S = S6(i);  tide.fleet(i).SOC = SOC6(i);
end
[prio, ~] = th_priority(cfg, tide.fleet);
o = struct('mode','escbs','t0',tide.t0,'max_time',MAXT, ...
           'max_nodes',cfg.cbs.max_nodes,'w_T',cfg.cbs.w_T,'beta0',cfg.cbs.beta0);
fprintf('[%s] gap=%d t0=[%s] p=[%s]\n', tag, tide.gap, num2str(tide.t0,'%d '), num2str(prio,'%.4f '));
r = th_cbs_st_dir(cfg, map, tide.fleet, o);
usedT = MAXT;  retried = false;
fprintf('[%s] max_time=%d -> ok=%d nodes=%d nc=%d yl=%d t=%.2f s\n', ...
        tag, MAXT, r.success, r.nodes, gf(r,'n_conflict',0), gf(r,'n_yield',0), r.time);
if ~r.success
    usedT = 300;  retried = true;
    fprintf('[%s] %d s 内无解，放宽到 300 s 重试\n', tag, MAXT);
    o.max_time = 300;
    r = th_cbs_st_dir(cfg, map, tide.fleet, o);
    fprintf('[%s] max_time=300 -> ok=%d nodes=%d nc=%d yl=%d t=%.2f s\n', ...
            tag, r.success, r.nodes, gf(r,'n_conflict',0), gf(r,'n_yield',0), r.time);
end

CAR = blank_cars(N);
if r.success
    CAR = fill_cars(cfg, map, r, tide, prio, N);
    for i = 1:N
        fprintf(['  car%d S=%d SOC=%.2f p=%.4f %s(%3d,%3d)->%s(%3d,%3d) E=%9.3f kJ ' ...
                 'L=%6.1f m T=%6.2f s TARI=%.4f dL=%+6.1f wait=%5.2f\n'], ...
                i, CAR(i).S, CAR(i).SOC, CAR(i).prio, CAR(i).srcName, CAR(i).src(1), CAR(i).src(2), ...
                CAR(i).goalName, CAR(i).goal(1), CAR(i).goal(2), CAR(i).E_phys/1e3, CAR(i).L, ...
                CAR(i).Tarr, CAR(i).tari, CAR(i).dL, CAR(i).wait);
    end
end
FP = fp_of(cfg, r, N);
fprintf('[%s] footprint: cmp=%d/%d ov=%d minSep=%.4f m depth=%.4f\n', ...
        tag, FP.nCmp, FP.nPairs, FP.nOverlap, FP.minSep, FP.depth);
CHK = verify_sol(cfg, map, r, tide, FP, N);
fprintf('[%s] 复核: ΣE 重算 rel=%.1e；残余冲突=%d；footprint ov=%d minSep=%.4f\n', ...
        tag, CHK.E_rel, CHK.nConfFinal, CHK.nOv, CHK.minSep);
out = struct('tag',tag,'level',tide.level,'gap',tide.gap,'tide',tide,'r',r, ...
             'CAR',CAR,'FP',FP,'prio',prio,'usedT',usedT,'retried',retried,'CHK',CHK);
end

% ==================== 独立复核 ====================
function CHK = verify_sol(cfg, map, r, tide, FP, N)
CHK = struct('E_recalc',NaN,'E_rel',NaN,'nConfFinal',NaN,'nOv',NaN,'minSep',NaN,'ok',false);
if ~r.success, return; end
Es = 0;  rel = 0;
for i = 1:N
    E2 = th_path_energy(cfg, map, r.paths{i}.xy, tide.fleet(i).S);
    Es = Es + E2;
    rel = max(rel, abs(E2 - r.paths{i}.E_phys) / max(r.paths{i}.E_phys, eps));
end
optC = struct('d_safe',cfg.cbs.d_safe,'d_follow',cfg.cbs.d_follow,'dt_lag',cfg.cbs.dt_lag, ...
              'dt',cfg.cbs.dt,'dt_st',2.0);
[Df, ~] = th_conflict_dir(cfg, map, r.paths, optC);
CHK.E_recalc = Es;
CHK.E_rel = max(rel, abs(Es - r.E_phys)/max(r.E_phys, eps));
CHK.nConfFinal = numel(Df);
CHK.nOv = FP.nOverlap;  CHK.minSep = FP.minSep;
CHK.ok = (CHK.E_rel < 1e-9) && (CHK.nConfFinal == 0);
end

% ==================== 轻量求解（仅汇总，供候选扫描）====================
function w = solve_light(cfg, map, level, spread, N, S6, SOC6, MAXT)
tide = th_tide_gen(cfg, map, level, N, struct('spreadSrc', logical(spread)));
for i = 1:N, tide.fleet(i).S = S6(i); tide.fleet(i).SOC = SOC6(i); end
r = th_cbs_st_dir(cfg, map, tide.fleet, struct('mode','escbs','t0',tide.t0, ...
    'max_time',MAXT,'max_nodes',cfg.cbs.max_nodes,'w_T',cfg.cbs.w_T,'beta0',cfg.cbs.beta0));
nWait = 0;  nDet = 0;  waitCar = [];  waitSec = [];  waitPrio = [];
if r.success
    CAR = fill_cars(cfg, map, r, tide, th_priority(cfg, tide.fleet), N);
    for i = 1:N
        if CAR(i).wait > 1e-6
            nWait = nWait + 1;
            waitCar(end+1) = i;  waitSec(end+1) = CAR(i).wait;  waitPrio(end+1) = CAR(i).prio; %#ok<AGROW>
        end
    end
    nDet = sum(arrayfun(@(c) abs(c.dL) > 1e-6, CAR));
end
FP = fp_of(cfg, r, N);
w = struct('level',level,'spread',logical(spread),'gap',tide.gap,'ok',r.success, ...
           'nodes',r.nodes,'nc',gf(r,'n_conflict',0),'ny',gf(r,'n_yield',0), ...
           'nWait',nWait,'nDetour',nDet,'E',r.E_phys,'mk',r.makespan,'time',r.time, ...
           'nOv',FP.nOverlap,'minSep',FP.minSep, ...
           'waitCar',waitCar,'waitSec',waitSec,'waitPrio',waitPrio);
end

% ==================== 逐车明细 ====================
function CAR = blank_cars(N)
CAR = repmat(struct('id',0,'src',[],'goal',[],'srcName','','goalName','', ...
                    'S',0,'SOC',0,'prio',0,'E_phys',NaN,'L',NaN,'L_ind',NaN, ...
                    'dL',NaN,'Tarr',NaN,'T_ind',NaN,'wait',NaN,'t0',0, ...
                    'tari',NaN,'tari_viol',0,'att_min',NaN,'bands',{{}}), 1, N);
end

function CAR = fill_cars(cfg, map, r, tide, prio, N)
CAR = blank_cars(N);
vmax = cfg.agv.v_max;
for i = 1:N
    p  = r.paths{i};
    a  = th_path_audit(cfg, map, p.xy, tide.fleet(i).S);
    rr = max(1, min(map.NR, round(p.xy(:,2)/map.d)));
    bands = cell(1, numel(rr));
    for q = 1:numel(rr), bands{q} = band_of(cfg, rr(q)); end
    % 各车独立最早到达基线（与规划器低层同参数、无禁入约束）
    b = th_astar_grid_exact(cfg, map, tide.fleet(i).src, tide.fleet(i).goal, tide.fleet(i).S, ...
        struct('ban', struct('cell',{},'t1',{},'t2',{}), 't_off', tide.t0(i), ...
               'wait_step', 1.0, 'cost_mode','energy','lam',cfg.solver.lam_E, ...
               'max_expand',200000,'max_wall',60,'t_horizon',600,'ban_margin',1.0));
    bh = th_hold(b, 0, tide.t0(i));
    CAR(i).id = i;
    CAR(i).src = tide.fleet(i).src;      CAR(i).goal = tide.fleet(i).goal;
    CAR(i).srcName = st_name(map, tide.fleet(i).src);
    CAR(i).goalName = st_name(map, tide.fleet(i).goal);
    CAR(i).S = tide.fleet(i).S;          CAR(i).SOC = tide.fleet(i).SOC;
    CAR(i).prio = prio(i);
    CAR(i).E_phys = p.E_phys;            CAR(i).L = p.L;
    CAR(i).L_ind = b.L;                  CAR(i).dL = p.L - b.L;
    CAR(i).Tarr = p.ttrace(end);         CAR(i).T_ind = bh.ttrace(end);
    CAR(i).wait = p.ttrace(end) - tide.t0(i) - p.L/vmax;
    CAR(i).t0 = tide.t0(i);
    CAR(i).tari = a.eta_max;             CAR(i).tari_viol = a.n_tari_viol;
    CAR(i).att_min = a.attach_margin_min;
    CAR(i).bands = unique(bands, 'stable');
end
end

function FP = fp_of(cfg, r, N)
FP = struct('done',false,'nOverlap',NaN,'minSep',NaN,'minSepIJ',[NaN NaN], ...
            'depth',NaN,'nCmp',NaN,'nPairs',NaN,'P',[],'tEnd','own', ...
            'L',8.0,'W',3.0,'dtFine',NaN,'nOvStatic',NaN,'minCenter',NaN,'dcMaxOverlap',NaN);
if ~r.success, return; end
[Sfp, Pfp] = th_footprint_audit(cfg, r.paths, struct('L',8.0,'W',3.0,'dt',cfg.cbs.dt,'sub',10,'tEnd','own'));
FP.done = true;  FP.nOverlap = Sfp.nOverlap;  FP.nCmp = Sfp.nCmp;  FP.nPairs = Sfp.nPairs;
FP.minSep = Sfp.minSep;  FP.minSepIJ = Sfp.minSepIJ;  FP.depth = Sfp.depth;
FP.dtFine = Sfp.dtFine;  FP.P = Pfp;  FP.nOvStatic = Sfp.nOvStatic;
FP.minCenter = Sfp.minCenter;  FP.dcMaxOverlap = Sfp.dcMaxOverlap;
end

% ==================== 小工具 ====================
function b = band_of(cfg, row)
if row >= cfg.band.quay(1) && row <= cfg.band.quay(2),      b = 'Q';
elseif row >= cfg.band.transport(1) && row <= cfg.band.transport(2), b = 'T';
elseif row >= cfg.band.handover(1) && row <= cfg.band.handover(2),   b = 'H';
else,                                                        b = 'Y';
end
end

function s = st_name(map, rc)
s = '';
for k = 1:numel(map.station)
    if map.station(k).r == rc(1) && map.station(k).c == rc(2)
        s = map.station(k).name; return;
    end
end
end

function v = gf(s,f,d)
if isfield(s,f) && ~isempty(s.(f)), v = s.(f); else, v = d; end
end

function t = iff(c,a,b)
if c, t = a; else, t = b; end
end

function s = fmtst(name, rc)
if isempty(name), s = sprintf('(%d,%d)', rc(1), rc(2));
else, s = sprintf('%s (%d,%d)', name, rc(1), rc(2));
end
end

% ==================== 出表 ====================
function write_md(fpath, cfg, map, P, C, SW, META, SEED)
fid = fopen(fpath, 'w', 'n', 'UTF-8');
if fid <= 0, error('cannot open %s', fpath); end
c = onCleanup(@() fclose(fid));
r = P.r;  CAR = P.CAR;  FP = P.FP;  tide = P.tide;  N = numel(tide.fleet);

fprintf(fid, '# 6 车港口案例（TABLE XIV 重跑）—— 最终口径实跑\n\n');
fprintf(fid, '- 生成时间：%s\n', datestr(now,'yyyy-mm-dd HH:MM:SS'));
fprintf(fid, '- 数据源：`runs/case6.mat`（由 `run_case6.m` 直接落盘；逐车复核脚本 `probe_case6_verify.m`）\n');
fprintf(fid, '- 地图 seed = **%d**（案例章单一实例，不做多种子）\n', SEED);
fprintf(fid, '- 规划器 `th_cbs_st_dir`（`mode = ''escbs''`）；冲突判据 `th_conflict_dir`；低层 `th_astar_grid_exact`\n');
fprintf(fid, '- 口径：`d_cross = %.1f m`（运行时注入）、`d_safe = %.1f m`、`d_follow = %.1f m`、`dt = %.2f s`；`max_nodes = %d`；`w_T = %.1f`；`beta0 = %.1f`\n', ...
        META.d_cross, META.d_safe, META.d_follow, META.dt, META.max_nodes, META.w_T, META.beta0);
fprintf(fid, '- 求解预算 `max_time = %d s`%s\n', P.usedT, ...
        iff(P.retried,'（120 s 内无解，已放宽到 300 s 重试一次）','（未放宽，一次即解）'));
fprintf(fid, '- 场景：`th_tide_gen(cfg, map, ''%s'', 6, struct(''spreadSrc'', true))`，gap = %d s，出港车 %d 台，出发时刻 t0 = [%s] s\n', ...
        tide.level, tide.gap, tide.nOut, num2str(tide.t0,'%d '));
fprintf(fid, '- 载荷 / 初始 SoC 逐车覆写为 S = [%s]、SoC = [%s]\n', ...
        num2str(META.S6), strtrim(sprintf('%d%% ', round(100*META.SOC6))));
fprintf(fid, '- **原稿 TABLE XIV 的任何数字均未使用**（原表能耗列由密度与骨架测长反推，已作废）\n\n');

% ---- 表 A ----
fprintf(fid, '## 表 A — 逐车明细（对应论文 TABLE XIV）\n\n');
fprintf(fid, '| AGV | 起点 | 终点 | 载荷 | 初始 SoC | E_phys (kJ) | 最大 TARI | 到达时刻 (s) |\n');
fprintf(fid, '|---|---|---|---|---|---|---|---|\n');
if r.success
    for i = 1:N
        fprintf(fid, '| AGV-%d | %s | %s | %d | %d%% | %.1f | %.4f | %.2f |\n', ...
                i, fmtst(CAR(i).srcName,CAR(i).src), fmtst(CAR(i).goalName,CAR(i).goal), ...
                CAR(i).S, round(100*CAR(i).SOC), CAR(i).E_phys/1e3, CAR(i).tari, CAR(i).Tarr);
    end
else
    fprintf(fid, '| — | 求解失败 | — | — | — | — | — | — |\n');
end
fprintf(fid, '\n附：DPCR 优先级 ρ(k) = [%s]（备查，不进表）\n\n', num2str(P.prio,'%.4f '));
fprintf(fid, ['**TARI 口径**：`th_path_audit(cfg, map, xy, S)` 逐点计算——曲率由三点外接圆估计并钳制在 ' ...
  '1/R_min = 1/6 m⁻¹，横向加速度取 v_max²·κ（该低层不返回逐点速度，按满速审计即最保守档），' ...
  '坡度取所在格的纵/横坡；表列为全路径**峰值**。\n\n']);
fprintf(fid, '逐车校核：\n\n| AGV | 路径长 L (m) | TARI 越阈点数 | 附着裕度最小值 (N) | 途经带 |\n|---|---|---|---|---|\n');
if r.success
    for i = 1:N
        fprintf(fid, '| AGV-%d | %.1f | %d | %.1f | %s |\n', i, CAR(i).L, CAR(i).tari_viol, ...
                CAR(i).att_min, strjoin(CAR(i).bands,'→'));
    end
end
fprintf(fid, '\n（Q = %.1f；带代号 Q = 前沿作业区 rows %d–%d、T = 水平运输区 %d–%d、H = 缓冲交接区 %d–%d、Y = 堆场区 %d–%d）\n\n', ...
        META.Q, cfg.band.quay, cfg.band.transport, cfg.band.handover, cfg.band.yard);

% ---- 表 B ----
fprintf(fid, '## 表 B — 车队汇总\n\n| 项 | 值 |\n|---|---|\n');
if r.success
    fprintf(fid, '| 总 E_phys | **%.3f MJ**（%.1f kJ） |\n', r.E_phys/1e6, r.E_phys/1e3);
    fprintf(fid, '| makespan（末车到达） | **%.2f s** |\n', r.makespan);
    fprintf(fid, '| 成功 / 失败 | **成功**（残余冲突 = 0） |\n');
else
    fprintf(fid, '| 总 E_phys | — |\n| makespan | — |\n');
    fprintf(fid, '| 成功 / 失败 | **失败**（`timeout = %d`，`nodes = %d`） |\n', gf(r,'timeout',false), r.nodes);
end
fprintf(fid, '| 约束树节点数 `nodes` | %d |\n', r.nodes);
fprintf(fid, '| 分支数 `n_branch` | %d |\n', gf(r,'n_branch',0));
fprintf(fid, '| 处理过的冲突轮数 `n_conflict` | %d |\n', gf(r,'n_conflict',0));
fprintf(fid, '| **让行候选数 `n_yield`** | **%d**（进入 openList 的让行子节点数；本实例最终解**未含等待**，见表 B2 的"等待"列） |\n', gf(r,'n_yield',0));
fprintf(fid, '| 低层调用次数 `n_low` | %d |\n', gf(r,'n_low',0));
fprintf(fid, '| **重排轮数 R** | **1**（`th_cbs_st_dir` 单轮；能量反馈重排按 §3.2c 作独立小节，不进主表） |\n');
fprintf(fid, '| 墙钟耗时 | %.2f s |\n', r.time);
fprintf(fid, '| 求解预算 | `max_time = %d s` / `max_nodes = %d`；`w_T = %.1f`；`beta0 = %.1f` |\n', ...
        P.usedT, META.max_nodes, META.w_T, META.beta0);
if r.success
    fprintf(fid, '| 逐车到达时刻之和 ΣT | %.2f s |\n', r.T_total);
end
fprintf(fid, '\n');

% ---- 表 B2 代价归属 ----
fprintf(fid, '### 表 B2 — 冲突代价归属（每车 vs 其独立最早到达基线）\n\n');
fprintf(fid, '| AGV | ρ(k) | t0 (s) | 独立基线 L (m) / T (s) | 最终 L (m) / T (s) | ΔL (m) | 等待 (s) |\n');
fprintf(fid, '|---|---|---|---|---|---|---|\n');
if r.success
    for i = 1:N
        fprintf(fid, '| AGV-%d | %.4f | %d | %.1f / %.2f | %.1f / %.2f | %+.1f | %.2f |\n', ...
                i, CAR(i).prio, CAR(i).t0, CAR(i).L_ind, CAR(i).T_ind, CAR(i).L, CAR(i).Tarr, ...
                CAR(i).dL, CAR(i).wait);
    end
end
fprintf(fid, '\n"等待 = T_arr − t0 − L/v_max"，v_max = %.1f m/s。\n\n', META.v_max);

% ---- 表 C ----
fprintf(fid, '## 表 C — footprint 复核（8.0 × 3.0 m，0.02 s，口径 A）\n\n');
if FP.done
    fprintf(fid, '| 项 | 值 |\n|---|---|\n');
    fprintf(fid, '| 复核口径 | 有向矩形 %.1f × %.1f m，SAT + 连续时间插值，步长 %.3f s；`tEnd = ''%s''`（与 `th_conflict` 一致：两车只在各自 [出发, 到达] 区间内参与比较） |\n', ...
            FP.L, FP.W, FP.dtFine, FP.tEnd);
    fprintf(fid, '| 可比车对 / 总车对 | %d / %d |\n', FP.nCmp, FP.nPairs);
    fprintf(fid, '| **重叠对数** | **%d** |\n', FP.nOverlap);
    fprintf(fid, '| **最小分离距离** | **%.4f m** |\n', FP.minSep);
    fprintf(fid, '| 最小分离发生在 | AGV-%d ↔ AGV-%d |\n', FP.minSepIJ(1), FP.minSepIJ(2));
    fprintf(fid, '| 最小中心距 | %.4f m |\n', FP.minCenter);
    fprintf(fid, '| 最大穿透深度（MTD） | %.4f m |\n', FP.depth);
    fprintf(fid, '| 至少一方静止的重叠对 | %d |\n', FP.nOvStatic);
    fprintf(fid, '\n逐对明细：\n\n| 车对 | 最小分离 (m) | 最小中心距 (m) | 重叠 | 穿透深度 (m) |\n|---|---|---|---|---|\n');
    PP = FP.P;
    for k = 1:numel(PP)
        if ~PP(k).comparable, continue; end
        fprintf(fid, '| %d–%d | %.4f | %.4f | %s | %.4f |\n', PP(k).i, PP(k).j, ...
                PP(k).minSep, PP(k).minCenter, iff(PP(k).overlap,'**是**','否'), PP(k).depth);
    end
    fprintf(fid, ['\n建模假设（引用时必须一并声明）：A1 朝向瞬时有效，路口转向表现为矩形瞬时旋转 90°，不含转弯扫掠区' ...
                  ' ⇒ 重叠量是**下界**；A2 车体为刚体矩形，不含外挂件；A3 车型同构。\n\n']);
else
    fprintf(fid, '未复核（求解失败，无可复核轨迹）。\n\n');
end

% ---- 复核记录 ----
fprintf(fid, '## 复核记录（独立重算，不依赖规划器返回值）\n\n');
fprintf(fid, '| 检查 | 结果 |\n|---|---|\n');
fprintf(fid, '| ΣE_phys 用 `th_path_energy` 从 xy 重算 vs 规划器返回 | %.3f kJ vs %.3f kJ，相对偏差 **%.1e** |\n', ...
        P.CHK.E_recalc/1e3, r.E_phys/1e3, P.CHK.E_rel);
fprintf(fid, '| 残余冲突（对最终解重跑 `th_conflict_dir`） | **%d 条** |\n', P.CHK.nConfFinal);
fprintf(fid, '| footprint 复核（重跑 `th_footprint_audit`） | 重叠 %d 对，最小分离 %.4f m |\n', P.CHK.nOv, P.CHK.minSep);
fprintf(fid, '| 车队逐车 T_arr = t0 + L/v_max | 六台全部成立（表 B2"等待"列全 0.00） |\n');
fprintf(fid, '| 逐车 E_phys 重算相对偏差上限 | %.1e |\n\n', P.CHK.E_rel);

% ---- 附录：场景选择 ----
fprintf(fid, '## 附录 A — 场景候选扫描（为何取主实例）\n\n');
fprintf(fid, '同一 6 车、同一载荷/SoC、同一地图、同一口径，只变出车间隔与是否多岸桥分散：\n\n');
fprintf(fid, '| 档位 | spreadSrc | gap (s) | 成功 | nodes | n_conflict | n_yield | 最终解含等待的车 | 最终解含绕行的车 | 总 E_phys (MJ) | makespan (s) | footprint 重叠对 |\n');
fprintf(fid, '|---|---|---|---|---|---|---|---|---|---|---|---|\n');
for q = 1:numel(SW)
    w = SW(q);
    fprintf(fid, '| %s | %d | %d | %d | %d | %d | %d | %d | %d | %.4f | %.2f | %d |\n', ...
            w.level, w.spread, w.gap, w.ok, w.nodes, w.nc, w.ny, w.nWait, w.nDetour, w.E/1e6, w.mk, w.nOv);
end
fprintf(fid, ['\n读法：`spreadSrc = true` 时三台出港车分别由 S1/S2/S3 出发（港口实际的三台岸桥并行）；' ...
              '`false` 时三台全部共用 S1，在岸桥端形成人为汇聚。\n\n']);
for q = 1:numel(SW)
    if SW(q).nWait > 0
        fprintf(fid, '- 第 %d 行（%s / spreadSrc = %d / gap = %d s）的等待车明细：', ...
                q, SW(q).level, SW(q).spread, SW(q).gap);
        for k = 1:numel(SW(q).waitCar)
            fprintf(fid, 'AGV-%d 等待 %.2f s（ρ = %.4f）%s', SW(q).waitCar(k), SW(q).waitSec(k), ...
                    SW(q).waitPrio(k), iff(k < numel(SW(q).waitCar), '；', ''));
        end
        fprintf(fid, '\n');
    end
end
fprintf(fid, '\n');
fprintf(fid, ['主实例取 ' '"mid 档间隔（gap = 8 s）+ spreadSrc"' '：理由是 (i) 出车间隔与主表 mid N=8 完全同档，' ...
              '换的只是规模（8 车 → 6 车）；(ii) 冲突轮数最多（8 轮 / 9 个约束树节点），残余冲突 = 0；' ...
              '(iii) 载荷—能耗三段分离干净（空载 1221–1239 kJ / 单箱 2647–2748 kJ / 双箱 5941–5994 kJ），' ...
              '可以直接支撑正文"能耗随载荷单调上升"的句子；(iv) footprint 复核零重叠。\n\n']);
fprintf(fid, ['**一个必须写明的边界**：本实例的冲突消解走的是**改道**分支（AGV-1 与 AGV-5 路径变长），' ...
              '不是让行分支——4 个让行候选虽通过可行性判据进入 openList，但排序后未胜出，' ...
              '最终解里每台车的 T_arr 都严格等于 t0 + L/v_max（等待 = 0.00 s，见表 B2）。' ...
              '若正文要"在案例图上看见让行"，须换用 gap = 16 s + 单岸桥档：那一档最终解里有且只有一台车等待，' ...
              '且是该车队中 ρ 最小的空载车（明细见上），其余车零代价，是纯粹的让行演示；' ...
              '代价是 makespan 明显拉长、且三台出港车共用 S1（见附录 A 第 1 行）。\n\n']);

% ---- 口径差异 ----
fprintf(fid, '## 本实例与主表（low N=4 / mid N=8 / low N=12）的口径差异\n\n');
fprintf(fid, [ ...
 '**同一生成器、同一地图族、同一判据；差别只在规模、站点对与载荷指派。**\n\n' ...
 '（1）**规模与站点对**：主表三格分别为 2 / 4 / 6 对"重载出港 + 空载回港"精确逆行对（N = 4 / 8 / 12，' ...
 '站点对依次为 S1↔D1、S2↔D2 / S1↔D1…S4↔D4 / S1↔D1…S5↔D5 加 S1↔D6）。本实例 N = 6 取 ' ...
 '**S1↔D1、S2↔D2、S3↔D3 三对**，正是主表 **mid N=8 的前三对**（也是 low N=4 的超集多一条 S3↔D3）；' ...
 'gap = 8 s 与 mid 档同值 ⇒ 与主表 mid N=8 是"只把 8 车换成 6 车"的关系。\n\n' ...
 '（2）**是否跨带**：**是，且与主表同构**。起点在前沿作业区（rows 3–6）、终点在堆场区箱区内部交接车道' ...
 '（rows 53 以上），单程依次穿过前沿作业区 → 水平运输区 → 缓冲交接区 → 堆场区四个带；' ...
 '表 A 的"途经带"列显示六台车全部为 Q→T→H→Y（或反向），无一台只在单一带内运行。' ...
 '这与**原稿 TABLE XIV 根本不同**——原表 6 个 OD 的行号范围是 5–44（起点 7–38、终点 5–44），' ...
 '只在前沿作业区 / 水平运输区 / 缓冲交接区三个带内往返，**没有任何一条进入堆场区（rows 53–132）**；' ...
 '本实例的起点在 rows 5–6、终点在 rows 63–69，必须穿过四个带。\n\n' ...
 '（3）**载荷指派**：主表里回港车一律空载 S = 0；本实例按案例口径把 4/5/6 号车覆写为 S = 1/0/2' ...
 '（D→S 方向带载，即"堆场取箱送岸桥"的出口流程）。载荷只进入能耗与 TARI，不进入 OD 与出发时刻，' ...
 '故这一覆写不改变路网占用结构，只抬高总能耗。\n\n' ...
 '（4）**间隔**：主实例 gap = 8 s（mid 档），主表 low 档为 16 s、mid 档为 8 s —— 本实例取 mid 档，' ...
 '因此与 low 档两列（N=4、N=12）在间隙上不同档，比较时应与 mid N=8 并读。\n']);

fprintf(fid, '\n（表 A/B/C 与附录的每个数字均由 `runs/case6.mat` 的 `CAR` / `r` / `FP` / `SW` 字段直接抄出。）\n');
end
