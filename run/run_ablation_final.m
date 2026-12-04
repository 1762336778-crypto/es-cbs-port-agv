function run_ablation_final(i0, i1, tag, armSel)
% RUN_ABLATION_FINAL  最终口径下的 2x2 消融四臂重跑（答 R2-1 / R3-3）
%
%   口径（与 run_multiseed30_dir.m 逐字同源）：
%     规划器  th_cbs_st_dir（th_conflict_dir 方向感知判据，d_cross = 9.0 m）
%     低层    th_astar_grid_exact（精确低层，不截断下坡负代价）
%     预算    max_time = 120 s / max_nodes = 2000
%     种子    30 个互质种子 x 3 工况（low4 / mid8 / low12）
%
%   四臂（只改 allowYield / useBias 两个开关，低层与判据完全相同）：
%     A_cbs    基准 CBS        mode='cbs'                        （无让行、无偏置）
%     B_bias   仅偏置          mode='escbs' allowYield=0 useBias=1（= escbs_noyield）
%     C_yield  仅让行          mode='escbs' allowYield=1 useBias=0（= escbs_nobias）
%     D_full   完整 ES-CBS     mode='escbs' allowYield=1 useBias=1
%
%   臂映射与 th_cbs.m 的 escbs_noyield / escbs_nobias 定义逐字一致；
%   本脚本直接调用 th_cbs_st_dir（th_cbs.m 只会路由到 th_cbs_st）。
%
% 用法（3 路并行，按种子分段，落到不同 tag）：
%   matlab -batch "cd('<repo>'); run_ablation_final(1,10,'a')"
%   matlab -batch "... run_ablation_final(11,20,'b')"
%   matlab -batch "... run_ablation_final(21,30,'c')"
%
% 输出
%   runs\abf_<tag>.mat   PS（逐记录）+ META
%   runs\abf_<tag>.log   逐行日志（UTF-8，追加并立即关闭）

if nargin < 1 || isempty(i0), i0 = 1; end
if nargin < 2 || isempty(i1), i1 = 30; end
if nargin < 3 || isempty(tag), tag = 'all'; end
if nargin < 4 || isempty(armSel), armSel = {'A_cbs','B_bias','C_yield','D_full'}; end

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');
if ~exist(rd, 'dir'), mkdir(rd); end

SEEDS_ALL = [7 11 19 23 31 37 41 43 47 53 59 61 67 71 73 79 83 89 97 101 ...
             103 107 109 113 127 131 137 139 149 151 157 163 167 173 179 181 ...
             191 193 197 199 211 223 227 229 233 239 241 251 257 263];
i1 = min(i1, numel(SEEDS_ALL));
SEEDS = SEEDS_ALL(i0:i1);

CELLS = {'low', 4; 'mid', 8; 'low', 12};
ARMS  = armSel;
MAXT  = 120;

cfg = th_config();
cfg.cbs.d_cross = 9.0;          % 唯一的运行时口径改动（与 run_multiseed30_dir 一致）

% ---- 口径硬校验：任一条不成立即停，不带错口径跑 360 次 ----
assert(abs(cfg.cbs.d_safe   - 3.0) < 1e-12, 'd_safe 必须为 3.0 m');
assert(abs(cfg.cbs.d_follow - 9.0) < 1e-12, 'd_follow 必须为 9.0 m');
assert(abs(cfg.cbs.d_cross  - 9.0) < 1e-12, 'd_cross 必须为 9.0 m');
assert(cfg.cbs.max_nodes == 2000, 'max_nodes 必须为 2000');
assert(abs(cfg.cbs.dt - 0.20) < 1e-12, 'cfg.cbs.dt 必须为 0.2 s');
assert(cfg.cbs.w_T == 0, 'w_T 必须为 0（目标 = 能耗）');
assert(abs(cfg.cbs.beta0 - 1.0) < 1e-12, 'beta0 必须为 1.0');

META = struct('d_cross', cfg.cbs.d_cross, 'd_safe', cfg.cbs.d_safe, ...
              'd_follow', cfg.cbs.d_follow, 'max_time', MAXT, ...
              'max_nodes', cfg.cbs.max_nodes, 'conflict_fn', 'th_conflict_dir', ...
              'planner', 'th_cbs_st_dir', 'lowlevel', 'th_astar_grid_exact', ...
              'w_T', cfg.cbs.w_T, 'beta0', cfg.cbs.beta0, ...
              'w_h', cfg.solver.w_h, 'dE_ref', 'th_yield_cost(maxS)');

PS = repmat(blank_rec(), 1, 0);
fmat = fullfile(rd, sprintf('abf_%s.mat', tag));
flog = fullfile(rd, sprintf('abf_%s.log', tag));

if ~exist(fmat, 'file')
    wlog(flog, '=== ablation-final tag=%s  seed idx %d..%d (共 %d 个) ===\n', ...
         tag, i0, i1, numel(SEEDS));
    wlog(flog, '=== planner=th_cbs_st_dir  d_cross=%.1f  low=th_astar_grid_exact  max_time=%d s  max_nodes=%d ===\n', ...
         cfg.cbs.d_cross, MAXT, cfg.cbs.max_nodes);
    wlog(flog, '=== 种子 = %s ===\n', mat2str(SEEDS));
    wlog(flog, '%-6s %-5s %-3s %-8s %-3s %11s %11s %8s %8s %6s %5s %4s %7s\n', ...
         'seed','cell','N','arm','ok','E_phys/MJ','E_obj/MJ','T_sum','makespan','nodes','yld','to','t/s');
else
    try
        d = load(fmat);
        if isfield(d, 'PS') && ~isempty(d.PS)
            PS = d.PS;
            wlog(flog, '[resume] 已有 %d 条记录，续跑\n', numel(PS));
        end
    catch
        wlog(flog, '[resume] 旧文件不可读，从头跑\n');
    end
end

have = containers.Map('KeyType', 'char', 'ValueType', 'logical');
for k = 1:numel(PS)
    have(sprintf('%d|%s|%d|%s', PS(k).seed, PS(k).level, PS(k).N, PS(k).arm)) = true;
end

tAll = tic;
for s = 1:numel(SEEDS)
    sd = SEEDS(s);
    map = th_port_map(cfg, sd);
    for ic = 1:size(CELLS, 1)
        lv = CELLS{ic, 1};  N = CELLS{ic, 2};
        tide = th_tide_gen(cfg, map, lv, N, struct('spreadSrc', true));
        for ia = 1:numel(ARMS)
            key = sprintf('%d|%s|%d|%s', sd, lv, N, ARMS{ia});
            if isKey(have, key), continue; end

            [md, ay, ub] = arm_map(ARMS{ia});
            o = struct('mode', md, 't0', tide.t0, 'max_time', MAXT);
            if ~isempty(ay), o.allowYield = ay; end
            if ~isempty(ub), o.useBias    = ub; end

            r = th_cbs_st_dir(cfg, map, tide.fleet, o);

            k = numel(PS) + 1;
            rec = blank_rec();
            rec.seed     = sd;
            rec.level    = lv;
            rec.N        = N;
            rec.arm      = ARMS{ia};
            rec.mode     = md;
            rec.allowYld = double(ay);      % NaN 表示沿用模式缺省
            rec.useBias  = double(ub);
            rec.success  = logical(r.success);
            rec.E_phys   = gf(r, 'E_phys',   NaN);
            rec.E_obj    = gf(r, 'E_total',  NaN);
            rec.T_total  = gf(r, 'T_total',  NaN);
            rec.makespan = gf(r, 'makespan', NaN);
            rec.nodes    = r.nodes;
            rec.n_conf   = gf(r, 'n_conflict', 0);
            rec.n_yield  = gf(r, 'n_yield', 0);
            rec.n_low    = gf(r, 'n_low', 0);
            rec.time     = r.time;
            rec.timeout  = logical(gf(r, 'timeout', false));
            PS(k) = rec;
            have(key) = true;

            wlog(flog, 'seed=%-6d %-5s %-3d %-8s %-3d %11.3f %11.3f %8.2f %8.2f %6d %5d %4d %7.2f\n', ...
                 sd, lv, N, ARMS{ia}, rec.success, rec.E_phys/1e6, rec.E_obj/1e6, ...
                 rec.T_total, rec.makespan, rec.nodes, rec.n_yield, rec.timeout, rec.time);

            save([fmat '.tmp'], 'PS', 'SEEDS', 'CELLS', 'ARMS', 'META');
            movefile([fmat '.tmp'], fmat, 'f');
        end
    end
    wlog(flog, '   [seed %d done, elapsed %.0f s]\n', sd, toc(tAll));
end

save(fmat, 'PS', 'SEEDS', 'CELLS', 'ARMS', 'META');

fprintf('\n---- %s 各臂成功数 ----\n', tag);
for ia = 1:numel(ARMS)
    idx = find(strcmp({PS.arm}, ARMS{ia}));
    fprintf('%-8s %2d/%2d\n', ARMS{ia}, sum([PS(idx).success]), numel(idx));
end
fprintf('ABF_DONE tag=%s n=%d 用时 %.0f s\n', tag, numel(PS), toc(tAll));
end

% ---------------------------------------------------------------
function [md, ay, ub] = arm_map(arm)
% 与 th_cbs.m 的消融模式映射逐字一致；空值 = 沿用该模式的缺省开关
switch arm
    case 'A_cbs'
        md = 'cbs';    ay = [];    ub = [];
    case 'B_bias'
        md = 'escbs';  ay = false; ub = true;
    case 'C_yield'
        md = 'escbs';  ay = true;  ub = false;
    case 'D_full'
        md = 'escbs';  ay = true;  ub = true;
    case 'A0_nofocal'
        % 补充臂：保留 ES-CBS 骨架（ECBS focal 开启）但两个开关都关
        % 用于把「偏置」与「focal 排序层」解耦；不是论文的四臂之一。
        md = 'escbs';  ay = false; ub = false;
    otherwise
        error('未知臂 %s', arm);
end
end

function r = blank_rec()
r = struct('seed', 0, 'level', '', 'N', 0, 'arm', '', 'mode', '', ...
           'allowYld', NaN, 'useBias', NaN, 'success', false, ...
           'E_phys', NaN, 'E_obj', NaN, 'T_total', NaN, 'makespan', NaN, ...
           'nodes', 0, 'n_conf', 0, 'n_yield', 0, 'n_low', 0, ...
           'time', 0, 'timeout', false);
end

function v = gf(s, f, d)
if isfield(s, f) && ~isempty(s.(f)), v = s.(f); else, v = d; end
end

function wlog(flog, varargin)
fid = fopen(flog, 'a', 'n', 'UTF-8');
if fid > 0
    fprintf(fid, varargin{:});
    fclose(fid);
end
end
