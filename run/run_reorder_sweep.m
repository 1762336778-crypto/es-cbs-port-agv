function run_reorder_sweep(i0, i1, tag, normPrio)
% RUN_REORDER_SWEEP  重排收益测量：30 互质种子 × 3 工况 × R ∈ {1,2,3,4,6,8}
%
%   求解器 = escbs_solve_prio（th_cbs_st_prio：run_ct 真正消费 opt.prio）
%   口径 = th_conflict_dir + d_cross = 9.0 m + th_astar_grid_exact，
%          max_time = 120 s / max_nodes = 2000，beta0 = 1.0，w_T = 0
%   重排 = prio' = prio + 0.3·E_phys/max(E_phys)（规格原式，无额外归一化）
%          normPrio = true 时额外做旧实现的 min-max 归一化（敏感性对照臂）
%
% 用法（3 路并行，落到不同 tag，进程间互不覆盖）：
%   matlab -batch "cd('<repo>'); run_reorder_sweep(1,10,'r01')"
%   matlab -batch "... run_reorder_sweep(1,10,'n01',true)"      % 归一化对照臂
%
% 输出 runs\reorder_<tag>.mat / .log（逐记录落盘，可断点续跑）

if nargin < 1 || isempty(i0), i0 = 1; end
if nargin < 2 || isempty(i1), i1 = 30; end
if nargin < 3 || isempty(tag), tag = 'all'; end
if nargin < 4 || isempty(normPrio), normPrio = false; end

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');
if ~exist(rd, 'dir'), mkdir(rd); end

SEEDS = [7 11 19 23 31 37 41 43 47 53 59 61 67 71 73 79 83 89 97 101 ...
         103 107 109 113 127 131 137 139 149 151 157 163 167 173 179 181 ...
         191 193 197 199 211 223 227 229 233 239 241 251 257 263];
i1 = min(i1, numel(SEEDS));
SEEDS = SEEDS(i0:i1);

CELLS = {'low', 4; 'mid', 8; 'low', 12};
RGB   = [1 2 3 4 6 8];
MAXT  = 120;

cfg = th_config();
cfg.cbs.d_cross = 9.0;
assert(abs(cfg.cbs.d_safe   - 3.0) < 1e-12, 'd_safe 必须为 3.0 m');
assert(abs(cfg.cbs.d_follow - 9.0) < 1e-12, 'd_follow 必须为 9.0 m');
assert(abs(cfg.cbs.d_cross  - 9.0) < 1e-12, 'd_cross 必须为 9.0 m');
assert(cfg.cbs.max_nodes == 2000, 'max_nodes 必须为 2000');
assert(cfg.cbs.beta0 == 1.0, 'beta0 必须为 1.0');
assert(cfg.cbs.w_T == 0, 'w_T 必须为 0');

META = struct('d_cross', cfg.cbs.d_cross, 'd_safe', cfg.cbs.d_safe, ...
              'd_follow', cfg.cbs.d_follow, 'max_time', MAXT, 'max_nodes', cfg.cbs.max_nodes, ...
              'beta0', cfg.cbs.beta0, 'w_T', cfg.cbs.w_T, ...
              'conflict_fn', 'th_conflict_dir', 'planner', 'th_cbs_st_prio', ...
              'solver', 'escbs_solve_prio', 'reorder', 'prio+0.3*E_phys/max(E_phys)', ...
              'normPrio', logical(normPrio), 'R_grid', RGB);

PS = repmat(blank_rec(), 1, 0);
fmat = fullfile(rd, sprintf('reorder_%s.mat', tag));
flog = fullfile(rd, sprintf('reorder_%s.log', tag));

if exist(fmat, 'file')
    try
        d = load(fmat);
        if isfield(d, 'PS') && ~isempty(d.PS)
            PS = d.PS;
            wlog(flog, '[resume] 已有 %d 条记录，续跑\n', numel(PS));
        end
    catch
        wlog(flog, '[resume] 旧文件不可读，从头跑\n');
    end
else
    wlog(flog, '=== reorder tag=%s  seed idx %d..%d（%d 个种子）===\n', tag, i0, i1, numel(SEEDS));
    wlog(flog, '=== planner=th_cbs_st_prio / solver=escbs_solve_prio；d_cross=%.1f；max_time=%d s；max_nodes=%d；beta0=%.1f；w_T=%.1f\n', ...
          cfg.cbs.d_cross, MAXT, cfg.cbs.max_nodes, cfg.cbs.beta0, cfg.cbs.w_T);
    wlog(flog, '=== R 网格 = %s；normPrio = %d；种子 = %s\n', mat2str(RGB), normPrio, mat2str(SEEDS));
end

have = containers.Map('KeyType', 'char', 'ValueType', 'logical');
for k = 1:numel(PS)
    have(sprintf('%d|%s|%d|%d', PS(k).seed, PS(k).level, PS(k).N, PS(k).R)) = true;
end

tAll = tic;
for s = 1:numel(SEEDS)
    sd = SEEDS(s);
    map = th_port_map(cfg, sd);
    for ic = 1:size(CELLS,1)
        lv = CELLS{ic,1};  N = CELLS{ic,2};
        tide = th_tide_gen(cfg, map, lv, N, struct('spreadSrc', true));
        for R = RGB
            key = sprintf('%d|%s|%d|%d', sd, lv, N, R);
            if isKey(have, key), continue; end
            t0c = tic;
            r = escbs_solve_prio(cfg, map, tide.fleet, ...
                    struct('R', R, 't0', tide.t0, 'max_time', MAXT, 'normPrio', normPrio));
            wall = toc(t0c);

            k = numel(PS) + 1;
            rec = blank_rec();
            rec.seed     = sd;
            rec.level    = lv;
            rec.N        = N;
            rec.R        = R;
            rec.success  = logical(r.success);
            rec.E_total  = gf(r, 'E_total',  NaN);
            rec.E_phys   = gf(r, 'E_phys',   NaN);
            rec.T_total  = gf(r, 'T_total',  NaN);
            rec.makespan = gf(r, 'makespan', NaN);
            rec.nodes    = r.nodes;
            rec.n_conf   = gf(r, 'n_conflict', 0);
            rec.n_yield  = gf(r, 'n_yield', 0);
            rec.timeout  = logical(gf(r, 'timeout', false));
            rec.time     = gf(r, 'time', NaN);            % 规划器自报耗时（最后一次 restart）
            rec.time_restart = gf(r, 'time_restart', NaN); % R 轮 restart 累计
            rec.wall     = wall;                           % 外部墙钟（含建图外的全部）
            rec.n_reorder= gf(r, 'n_reorder', 0);
            rec.n_ordchg = gf(r, 'n_ordchg', 0);
            rec.n_solchg = gf(r, 'n_solchg', 0);
            rec.n_distinct_E = gf(r, 'n_distinct_E', 0);
            if isfield(r,'log') && ~isempty(r.log)
                rec.log_E     = [r.log.E_total];
                rec.log_ok    = [r.log.success];
                rec.log_nodes = [r.log.nodes];
                rec.log_ord   = [r.log.ordchg];
                rec.log_dsol  = [r.log.dsol];
                rec.log_origt = [r.log.npair_chg];
                rec.log_dprio = [r.log.dprio];
                rec.prio0     = r.log(1).prio;
                rec.prioLast  = r.log(end).prio;
                rec.prio_src  = r.log(1).prio_src;
            end
            PS(k) = rec;
            have(key) = true;

            wlog(flog, 'seed=%-4d %-5s N=%-3d R=%-2d ok=%d E=%10.3f T=%8.2f mk=%8.2f nd=%5d nc=%4d yl=%3d to=%d wall=%7.2f re=%d ord=%d sol=%d nE=%d src=%s\n', ...
                 sd, lv, N, R, rec.success, rec.E_phys/1e6, rec.T_total, rec.makespan, ...
                 rec.nodes, rec.n_conf, rec.n_yield, rec.timeout, rec.wall, ...
                 rec.n_reorder, rec.n_ordchg, rec.n_solchg, rec.n_distinct_E, rec.prio_src);

            save([fmat '.tmp'], 'PS', 'SEEDS', 'CELLS', 'RGB', 'META');
            movefile([fmat '.tmp'], fmat, 'f');
        end
    end
    wlog(flog, '   [seed %d done, elapsed %.0f s]\n', sd, toc(tAll));
end

save(fmat, 'PS', 'SEEDS', 'CELLS', 'RGB', 'META');
fprintf('REORDER_SWEEP_DONE tag=%s n=%d elapsed=%.0f s\n', tag, numel(PS), toc(tAll));
end

% ---------------------------------------------------------------
function r = blank_rec()
r = struct('seed', 0, 'level', '', 'N', 0, 'R', 0, 'success', false, ...
           'E_total', NaN, 'E_phys', NaN, 'T_total', NaN, 'makespan', NaN, ...
           'nodes', 0, 'n_conf', 0, 'n_yield', 0, 'timeout', false, ...
           'time', NaN, 'time_restart', NaN, 'wall', NaN, ...
           'n_reorder', 0, 'n_ordchg', 0, 'n_solchg', 0, 'n_distinct_E', 0, ...
           'log_E', [], 'log_ok', [], 'log_nodes', [], 'log_ord', [], ...
           'log_dsol', [], 'log_origt', [], 'log_dprio', [], ...
           'prio0', [], 'prioLast', [], 'prio_src', '');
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
