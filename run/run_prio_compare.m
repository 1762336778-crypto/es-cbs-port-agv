function run_prio_compare(jobIdx, nJobs, maxSeeds)
% RUN_PRIO_COMPARE  固定优先级 / 随机优先级 / DPCR 三臂对照（答 Reviewer 3 第 3 条）
%
%   基座：th_cbs_st_priofix（= th_cbs_st_dir 的副本，仅把优先级来源改为可切换）
%   口径：30 互质种子 × 3 工况（low N=4 / mid N=8 / low N=12）× 3 个 prioMode
%         mode='escbs'（DPCR 与偏置都启用，让行启用），d_cross = 9.0 m，
%         精确网格低层，max_time = 120 s，max_nodes = 2000。
%   自检：prioMode='dpcr' 必须与 runs/dir_*.mat 的 escbs 主表记录逐位相同。
%
%   本脚本不改任何既有规划器文件；th_config.m 一字未动。
%
% 用法（最多 3 路并行；stride 分片 + 断点续跑）：
%   matlab -batch "cd('<repo>'); run_prio_compare(1,3)"
%
% 产出
%   runs\prio_cmp_w<k>.mat   PS 记录（含 E_phys / nodes / T / makespan / 成功位）
%   runs\prio_cmp_w<k>.log   逐行日志

if nargin < 1 || isempty(jobIdx), jobIdx = 1;  end
if nargin < 2 || isempty(nJobs),  nJobs  = 1;  end
if nargin < 3, maxSeeds = []; end

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');
if ~exist(rd, 'dir'), mkdir(rd); end

SEEDS = [7 11 19 23 31 37 41 43 47 53 59 61 67 71 73 79 83 89 97 101 ...
         103 107 109 113 127 131 137 139 149 151 157 163 167 173 179 181 ...
         191 193 197 199 211 223 227 229 233 239 241 251 257 263];
if ~isempty(maxSeeds), SEEDS = SEEDS(1:min(maxSeeds, numel(SEEDS))); end

CELLS = {'low', 4; 'mid', 8; 'low', 12};
PMODES = {'dpcr', 'fixed', 'random'};
MAXT = 120;

cfg = th_config();
cfg.cbs.d_cross = 9.0;                       % 与主表同口径，运行时注入

assert(abs(cfg.cbs.d_safe - 3.0) < 1e-12, 'd_safe 必须 3.0');
assert(abs(cfg.cbs.d_follow - 9.0) < 1e-12, 'd_follow 必须 9.0');
assert(cfg.cbs.max_nodes == 2000, 'max_nodes 必须 2000');

fmat = fullfile(rd, sprintf('prio_cmp_w%d.mat', jobIdx));
flog = fullfile(rd, sprintf('prio_cmp_w%d.log', jobIdx));
if ~exist(flog, 'file') || isempty(dir(flog))
    wlog(flog, '=== prio_compare worker %d/%d | 种子 %s | d_cross=%.1f | max_time=%d ===\n', ...
         jobIdx, nJobs, mat2str(SEEDS), cfg.cbs.d_cross, MAXT);
end

PS = repmat(blank_rec(), 1, 0);
PXY = {};  PTT = {};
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
    have(sprintf('%d|%s|%d|%s', PS(k).seed, PS(k).level, PS(k).N, PS(k).prioMode)) = true;
end

tAll = tic;
mine = find(mod((1:numel(SEEDS)) - 1, nJobs) == (jobIdx - 1));
for s = mine
    sd = SEEDS(s);
    map = th_port_map(cfg, sd);
    for ic = 1:size(CELLS, 1)
        lv = CELLS{ic, 1};  N = CELLS{ic, 2};
        tide = th_tide_gen(cfg, map, lv, N, struct('spreadSrc', true));
        for im = 1:numel(PMODES)
            key = sprintf('%d|%s|%d|%s', sd, lv, N, PMODES{im});
            if isKey(have, key), continue; end
            o = struct('mode', 'escbs', 't0', tide.t0, 'max_time', MAXT, ...
                       'prioMode', PMODES{im}, 'prioSeed', sd);
            r = th_cbs_st_priofix(cfg, map, tide.fleet, o);

            k = numel(PS) + 1;
            rec = blank_rec();
            rec.seed     = sd;
            rec.level    = lv;
            rec.N        = N;
            rec.prioMode = PMODES{im};
            rec.success  = logical(r.success);
            rec.E_phys   = gf(r, 'E_phys',   NaN);
            rec.T_total  = gf(r, 'T_total',  NaN);
            rec.makespan = gf(r, 'makespan', NaN);
            rec.nodes    = r.nodes;
            rec.n_conf   = gf(r, 'n_conflict', 0);
            rec.n_yield  = gf(r, 'n_yield', 0);
            rec.time     = r.time;
            rec.timeout  = logical(gf(r, 'timeout', false));
            rec.nPaths   = 0;
            PS(k) = rec;

            wxy = {}; wtt = {};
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
            PXY{k} = wxy;  PTT{k} = wtt; %#ok<AGROW>
            have(key) = true;

            wlog(flog, 'seed=%-4d %-5s N=%-3d %-6s ok=%d E=%10.3f T=%8.2f mk=%8.2f nd=%5d nc=%3d yl=%3d to=%d t=%7.2f\n', ...
                 sd, lv, N, PMODES{im}, rec.success, rec.E_phys/1e6, rec.T_total, ...
                 rec.makespan, rec.nodes, rec.n_conf, rec.n_yield, rec.timeout, rec.time);
            save([fmat '.tmp'], 'PS', 'PXY', 'PTT', 'SEEDS', 'CELLS', 'PMODES');
            movefile([fmat '.tmp'], fmat, 'f');
        end
    end
    wlog(flog, '   [seed %d done, elapsed %.0f s]\n', sd, toc(tAll));
end

save(fmat, 'PS', 'PXY', 'PTT', 'SEEDS', 'CELLS', 'PMODES');
fprintf('PRIO_CMP_DONE w%d n=%d 用时 %.0f s\n', jobIdx, numel(PS), toc(tAll));
end

% ---------------------------------------------------------------
function r = blank_rec()
r = struct('seed', 0, 'level', '', 'N', 0, 'prioMode', '', 'success', false, ...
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
