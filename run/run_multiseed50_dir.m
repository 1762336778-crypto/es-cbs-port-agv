function run_multiseed50_dir(i0, i1, tag, idxList)
% RUN_MULTISEED50_DIR  方向感知冲突判据 · 50 种子版：50 互质种子 × 3 工况 × 4 方法
%
%   与 run_multiseed30_dir.m **逐字同口径**，唯一差别是种子集由 30 扩到 50
%   （前 30 个与前作完全相同，后 20 个为新增）。口径、参数、站点、预算一律未改：
%     * 规划器   : modules\th_cbs_st_dir.m（th_cbs_st_exact.m 的副本 + th_conflict_dir）
%     * 判据     : cfg.cbs.d_cross = 9.0 m（运行时注入，th_config.m 未改）
%     * 预算     : max_time = 120 s，max_nodes = 2000
%     * 工况     : low N=4 / mid N=8 / low N=12，th_tide_gen spreadSrc=true
%     * 成功定义 : 残余冲突 = 0，且未触发 max_nodes / max_time
%
% 用法（分段并行，进程间互不覆盖）：
%   matlab -batch "cd('<repo>'); run_multiseed50_dir(1,13,'w1')"
%
% 输出
%   runs\dir50_<tag>.mat   PS 记录 + PXY/PTT（成功解 paths）+ META
%   runs\dir50_<tag>.log   逐行日志（UTF-8，逐条追加并立即关闭）

if nargin < 1 || isempty(i0), i0 = 1; end
if nargin < 2 || isempty(i1), i1 = 50; end
if nargin < 3 || isempty(tag), tag = 'all'; end

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');
if ~exist(rd, 'dir'), mkdir(rd); end

SEEDS_ALL = seeds50();
assert(numel(SEEDS_ALL) == 50, 'seeds50 必须给 50 个种子');
if nargin >= 4 && ~isempty(idxList)
    % 显式索引向量（按耗时做负载均衡的非连续分段；单元素也能正确表达）
    idx = idxList(:)';
    assert(all(idx >= 1 & idx <= numel(SEEDS_ALL)), '索引必须在 1..50');
    SEEDS = SEEDS_ALL(idx);
elseif numel(i0) > 1
    idx = i0(:)';
    assert(all(idx >= 1 & idx <= numel(SEEDS_ALL)), '索引必须在 1..50');
    SEEDS = SEEDS_ALL(idx);
else
    i1 = min(i1, numel(SEEDS_ALL));
    SEEDS = SEEDS_ALL(i0:i1);
end

CELLS   = {'low', 4; 'mid', 8; 'low', 12};
METHODS = {'cbs', 'icbs', 'pbs', 'escbs'};
MAXT    = 120;

cfg = th_config();
cfg.cbs.d_cross = 9.0;          % ★ 唯一的运行时口径改动（非平行几何的顶点判据半径）

% ---- 口径硬校验：任何一个不成立就停下来 ----
assert(abs(cfg.cbs.d_safe   - 3.0) < 1e-12, 'd_safe 必须为 3.0 m');
assert(abs(cfg.cbs.d_follow - 9.0) < 1e-12, 'd_follow 必须为 9.0 m');
assert(abs(cfg.cbs.d_cross  - 9.0) < 1e-12, 'd_cross 必须为 9.0 m');
assert(cfg.cbs.max_nodes == 2000, 'max_nodes 必须为 2000');
assert(abs(cfg.cbs.dt - 0.20) < 1e-12, 'cfg.cbs.dt 必须为 0.2 s');

META = struct('d_cross', cfg.cbs.d_cross, 'd_safe', cfg.cbs.d_safe, ...
              'd_follow', cfg.cbs.d_follow, 'max_time', MAXT, ...
              'max_nodes', cfg.cbs.max_nodes, 'conflict_fn', 'th_conflict_dir', ...
              'planner', 'th_cbs_st_dir', 'nSeeds', numel(SEEDS_ALL));

PS  = repmat(blank_rec(), 1, 0);
PXY = {};
PTT = {};

fmat = fullfile(rd, sprintf('dir50_%s.mat', tag));
flog = fullfile(rd, sprintf('dir50_%s.log', tag));
if ~exist(flog, 'file') || isempty(dir(flog))
    wlog(flog, '=== dir50 tag=%s  seed idx %d..%d (共 %d 个)  [d_cross=%.1f m, th_conflict_dir] ===\n', ...
         tag, i0, i1, numel(SEEDS), cfg.cbs.d_cross);
    wlog(flog, '=== 预算：max_time=%d s, max_nodes=%d；种子 = %s ===\n', ...
         MAXT, cfg.cbs.max_nodes, mat2str(SEEDS));
end

% ---- 断点续跑 ----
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
    have(sprintf('%d|%s|%d|%s', PS(k).seed, PS(k).level, PS(k).N, PS(k).mode)) = true;
end

% ---- 跨 tag 续跑：别的 dir50_*.mat 里已经算过的记录不再重算（最终由 merge 汇总）----
donors = dir(fullfile(rd, 'dir50_*.mat'));
nd = 0;
for q = 1:numel(donors)
    if strcmp(donors(q).name, sprintf('dir50_%s.mat', tag)), continue; end
    try
        dd = load(fullfile(rd, donors(q).name));
    catch
        continue;
    end
    if ~isfield(dd, 'PS'), continue; end
    nd = nd + 1;
    for k = 1:numel(dd.PS)
        have(sprintf('%d|%s|%d|%s', dd.PS(k).seed, dd.PS(k).level, dd.PS(k).N, dd.PS(k).mode)) = true;
    end
end
if nd > 0
    wlog(flog, '[resume] 另从 %d 个其它 dir50_*.mat 继承了已完成键\n', nd);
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
            save([fmat '.tmp'], 'PS', 'PXY', 'PTT', 'SEEDS', 'CELLS', 'METHODS', 'META');
            movefile([fmat '.tmp'], fmat, 'f');
        end
    end
    wlog(flog, '   [seed %d done, elapsed %.0f s]\n', sd, toc(tAll));
    fprintf('  [tag=%s] seed %d done, %d recs, elapsed %.0f s\n', tag, sd, numel(PS), toc(tAll));
end

save(fmat, 'PS', 'PXY', 'PTT', 'SEEDS', 'CELLS', 'METHODS', 'META');

fprintf('\n---- %s 各方法成功数 ----\n', tag);
for im = 1:numel(METHODS)
    idx = find(strcmp({PS.mode}, METHODS{im}));
    fprintf('%-6s %2d/%2d\n', METHODS{im}, sum([PS(idx).success]), numel(idx));
end
% ★ 完成标记同时写进日志：看门狗靠日志里的这一行判断"这一段跑完了"
%（原先只打到 stdout，看门狗读不到，会空转到重试上限）
wlog(flog, 'DIR50_RUN_DONE tag=%s n=%d\n', tag, numel(PS));
fprintf('DIR50_RUN_DONE tag=%s n=%d 用时 %.0f s\n', tag, numel(PS), toc(tAll));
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
fid = fopen(flog, 'a', 'n', 'UTF-8');
if fid > 0
    fprintf(fid, varargin{:});
    fclose(fid);
end
end
