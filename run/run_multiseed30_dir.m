function run_multiseed30_dir(i0, i1, tag)
% RUN_MULTISEED30_DIR  方向感知冲突判据重跑：30 互质种子 × 3 工况 × 4 方法
%
%   与 run_multiseed30_exact.m / run_fp_paths.m 逐字同口径（同种子集 / 同三个格子 /
%   同四方法 / max_time = 120 s / max_nodes = 2000 / 同 th_tide_gen spreadSrc 工况），
%   两处差别：
%     1) 规划器走 th_cbs_st_dir（= th_cbs_st_exact 的副本，冲突检测换成 th_conflict_dir）；
%     2) 运行时注入 cfg.cbs.d_cross = 9.0（不写进 th_config.m），并把每个成功解的
%        paths（xy + ttrace）落盘，供 modules\th_footprint_audit.m 后验复核。
%
%   被调用的 4 个基线文件（th_conflict / th_cbs_st_exact / th_astar_grid_exact /
%   th_config）一字未改；本脚本只做「副本 + 运行时参数」。
%
% 用法（分段并行，落到不同 tag，进程间互不覆盖）：
%   matlab -batch "cd('<repo>'); run_multiseed30_dir(1,5,'d01')"
%
% 输出
%   runs\dir_<tag>.mat   PS 记录 + PXY/PTT（成功解 paths）+ META
%   runs\dir_<tag>.log   逐行日志（UTF-8，逐条追加并立即关闭）

if nargin < 1 || isempty(i0), i0 = 1; end
if nargin < 2 || isempty(i1), i1 = 30; end
if nargin < 3 || isempty(tag), tag = 'all'; end

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');
if ~exist(rd, 'dir'), mkdir(rd); end

SEEDS = [7 11 19 23 31 37 41 43 47 53 59 61 67 71 73 79 83 89 97 101 ...
         103 107 109 113 127 131 137 139 149 151];
i1 = min(i1, numel(SEEDS));
SEEDS = SEEDS(i0:i1);

CELLS   = {'low', 4; 'mid', 8; 'low', 12};
METHODS = {'cbs', 'icbs', 'pbs', 'escbs'};
MAXT    = 120;

cfg = th_config();
cfg.cbs.d_cross = 9.0;          % ★ 唯一的运行时口径改动（非平行几何的顶点判据半径）

% ---- 口径硬校验：任何一个不成立就停下来，不要带着错口径跑 360 次 ----
assert(abs(cfg.cbs.d_safe   - 3.0) < 1e-12, 'd_safe 必须为 3.0 m');
assert(abs(cfg.cbs.d_follow - 9.0) < 1e-12, 'd_follow 必须为 9.0 m');
assert(abs(cfg.cbs.d_cross  - 9.0) < 1e-12, 'd_cross 必须为 9.0 m');
assert(cfg.cbs.max_nodes == 2000, 'max_nodes 必须为 2000');
assert(abs(cfg.cbs.dt - 0.20) < 1e-12, 'cfg.cbs.dt 必须为 0.2 s');

META = struct('d_cross', cfg.cbs.d_cross, 'd_safe', cfg.cbs.d_safe, ...
              'd_follow', cfg.cbs.d_follow, 'max_time', MAXT, ...
              'max_nodes', cfg.cbs.max_nodes, 'conflict_fn', 'th_conflict_dir', ...
              'planner', 'th_cbs_st_dir');

PS  = repmat(blank_rec(), 1, 0);
PXY = {};
PTT = {};

fmat = fullfile(rd, sprintf('dir_%s.mat', tag));
flog = fullfile(rd, sprintf('dir_%s.log', tag));
if ~exist(flog, 'file') || isempty(dir(flog))
    wlog(flog, '=== dir tag=%s  seed idx %d..%d (共 %d 个)  [d_cross=%.1f m, th_conflict_dir] ===\n', ...
         tag, i0, i1, numel(SEEDS), cfg.cbs.d_cross);
    wlog(flog, '=== 预算：max_time=%d s, max_nodes=%d；种子 = %s ===\n', ...
         MAXT, cfg.cbs.max_nodes, mat2str(SEEDS));
end

% ---- 断点续跑：逐记录落盘，重启后按 (seed|level|N|mode) 跳过已完成记录 ----
if exist(fmat, 'file')
    try
        d = load(fmat);
        if isfield(d, 'PS') && ~isempty(d.PS)
            PS = d.PS;  PXY = d.PXY;  PTT = d.PTT;
            wlog(flog, '[resume] 已有 %d 条记录，续跑\n', numel(PS));
        end
    catch
        wlog(flog, '[resume] 旧文件不可读，从头跑\n');
    end
end
have = containers.Map('KeyType', 'char', 'ValueType', 'logical');
for k = 1:numel(PS)
    % 键必须含 N：low N=4 与 low N=12 的 (seed,level,mode) 完全相同
    have(sprintf('%d|%s|%d|%s', PS(k).seed, PS(k).level, PS(k).N, PS(k).mode)) = true;
end

tAll = tic;
for s = 1:numel(SEEDS)
    sd = SEEDS(s);
    map = th_port_map(cfg, sd);
    for ic = 1:size(CELLS, 1)
        lv = CELLS{ic, 1};  N = CELLS{ic, 2};
        tide = th_tide_gen(cfg, map, lv, N, struct('spreadSrc', true));
        for im = 1:numel(METHODS)
            key = sprintf('%d|%s|%d|%s', sd, lv, N, METHODS{im});
            if isKey(have, key), continue; end
            o = struct('mode', METHODS{im}, 't0', tide.t0, 'max_time', MAXT);
            r = th_cbs_st_dir(cfg, map, tide.fleet, o);

            k = numel(PS) + 1;
            rec = blank_rec();
            rec.seed    = sd;
            rec.level   = lv;
            rec.N       = N;
            rec.mode    = METHODS{im};
            rec.success = logical(r.success);
            rec.E_phys  = gf(r, 'E_phys',  NaN);
            rec.T_total = gf(r, 'T_total', NaN);
            rec.makespan= gf(r, 'makespan',NaN);
            rec.nodes   = r.nodes;
            rec.n_conf  = gf(r, 'n_conflict', 0);
            rec.n_yield = gf(r, 'n_yield', 0);
            rec.time    = r.time;
            rec.timeout = logical(gf(r, 'timeout', false));
            rec.nPaths  = 0;
            PS(k) = rec;

            wxy = {};  wtt = {};
            if rec.success && isfield(r, 'paths') && ~isempty(r.paths)
                nP = numel(r.paths);
                wxy = cell(1, nP);  wtt = cell(1, nP);
                for q = 1:nP
                    if isstruct(r.paths{q}) && isfield(r.paths{q}, 'xy') && ~isempty(r.paths{q}.xy)
                        wxy{q} = r.paths{q}.xy;
                        wtt{q} = r.paths{q}.ttrace(:);
                    end
                end
                PS(k).nPaths = numel(wxy);
            end
            PXY{k} = wxy;   %#ok<AGROW>
            PTT{k} = wtt;   %#ok<AGROW>
            have(key) = true;

            wlog(flog, 'seed=%-4d %-5s N=%-3d %-6s ok=%d E=%10.3f T=%8.2f mk=%8.2f nd=%5d nc=%4d yl=%3d to=%d t=%7.2f np=%d\n', ...
                    sd, lv, N, METHODS{im}, rec.success, rec.E_phys/1e6, rec.T_total, ...
                    rec.makespan, rec.nodes, rec.n_conf, rec.n_yield, rec.timeout, ...
                    rec.time, PS(k).nPaths);
            % 逐记录落盘：先写临时文件再改名，避免中途被杀留下半个 mat
            save([fmat '.tmp'], 'PS', 'PXY', 'PTT', 'SEEDS', 'CELLS', 'METHODS', 'META');
            movefile([fmat '.tmp'], fmat, 'f');
        end
    end
    wlog(flog, '   [seed %d done, elapsed %.0f s]\n', sd, toc(tAll));
end

save(fmat, 'PS', 'PXY', 'PTT', 'SEEDS', 'CELLS', 'METHODS', 'META');

fprintf('\n---- %s 各方法成功数 ----\n', tag);
for im = 1:numel(METHODS)
    idx = find(strcmp({PS.mode}, METHODS{im}));
    fprintf('%-6s %2d/%2d\n', METHODS{im}, sum([PS(idx).success]), numel(idx));
end
fprintf('DIR_RUN_DONE tag=%s n=%d 用时 %.0f s\n', tag, numel(PS), toc(tAll));
end

% ---------------------------------------------------------------
function r = blank_rec()
r = struct('seed', 0, 'level', '', 'N', 0, 'mode', '', 'success', false, ...
           'E_phys', NaN, 'T_total', NaN, 'makespan', NaN, 'nodes', 0, ...
           'n_conf', 0, 'n_yield', 0, 'time', 0, 'timeout', false, 'nPaths', 0);
end

function v = gf(s, f, d)
if isfield(s, f) && ~isempty(s.(f)), v = s.(f); else, v = d; end
end

function wlog(flog, varargin)
% 追加一行日志并立即关闭：避免进程被外部杀掉时缓冲区里的进度一起丢失
fid = fopen(flog, 'a', 'n', 'UTF-8');
if fid > 0
    fprintf(fid, varargin{:});
    fclose(fid);
end
end
