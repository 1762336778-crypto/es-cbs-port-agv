function run_fp_paths(i0, i1, tag)
% RUN_FP_PATHS  重跑 30 互质种子 × 3 工况 × 4 方法，并把【每个成功解的 paths】落盘
%
%   与 run_multiseed30_exact.m 逐字同口径（同种子集 / 同三个格子 / 同四方法 /
%   max_time=120 s / max_nodes=2000 / 同 th_tide_gen spreadSrc 工况），
%   唯一增加的是把 r.paths（每车的 xy 与 ttrace）一并保存，
%   供 modules\th_footprint_audit.m 做车体轮廓后验复核。
%
%   不修改任何规划器文件；只是多存了一份中间产物。
%
% 用法（分段并行，落到不同 tag，进程间互不覆盖）：
%   matlab -batch "cd(getenv('FP_HOME')); addpath(fullfile(pwd,'modules')); run_fp_paths(1,3,'s01')"
%
% 输出
%   runs\fp_paths_<tag>.mat   PS 记录结构数组 + PXY/PTT（paths，逐记录 cell）
%   runs\fp_paths_<tag>.log   逐行日志（UTF-8）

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

PS  = repmat(blank_rec(), 1, 0);
PXY = {};
PTT = {};
T0  = {};

fmat = fullfile(rd, sprintf('fp_paths_%s.mat', tag));
flog = fullfile(rd, sprintf('fp_paths_%s.log', tag));
% 日志逐条追加并立即关闭：进程若被外部杀掉，已写出的记录不会留在缓冲区里丢掉
if ~exist(flog, 'file') || isempty(dir(flog))
    wlog(flog, '=== fp_paths tag=%s  seed idx %d..%d (共 %d 个)  [exact 低层, 存 paths] ===\n', ...
         tag, i0, i1, numel(SEEDS));
end

% ---- 断点续跑：本机同时有别的 MATLAB 作业，进程可能被内存压力杀掉，
%      因此【逐记录】落盘；重启后按 (seed|level|mode) 跳过已完成记录 ----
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
    % ★ 键必须含 N：low N=4 与 low N=12 的 (seed,level,mode) 完全相同，
    %   只用三元组会把 low12 整块误判成"已完成"而跳过（已踩过）。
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
            r = th_cbs_st_exact(cfg, map, tide.fleet, o);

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
            T0{ic} = tide.t0;   %#ok<AGROW>
            have(key) = true;

            wlog(flog, 'seed=%-4d %-5s N=%-3d %-6s ok=%d E=%10.3f T=%8.2f mk=%8.2f nd=%5d nc=%4d yl=%3d to=%d t=%7.2f np=%d\n', ...
                    sd, lv, N, METHODS{im}, rec.success, rec.E_phys/1e6, rec.T_total, ...
                    rec.makespan, rec.nodes, rec.n_conf, rec.n_yield, rec.timeout, ...
                    rec.time, PS(k).nPaths);
            % 逐记录落盘（被杀也只损失 1 条）；先写临时文件再改名，避免中途被杀留下半个 mat
            save([fmat '.tmp'], 'PS', 'PXY', 'PTT', 'SEEDS', 'CELLS', 'METHODS');
            movefile([fmat '.tmp'], fmat, 'f');
        end
    end
    wlog(flog, '   [seed %d done, elapsed %.0f s]\n', sd, toc(tAll));
end

save(fmat, 'PS', 'PXY', 'PTT', 'SEEDS', 'CELLS', 'METHODS');

fprintf('\n---- %s 各方法成功数 ----\n', tag);
for im = 1:numel(METHODS)
    idx = find(strcmp({PS.mode}, METHODS{im}));
    fprintf('%-6s %2d/%2d\n', METHODS{im}, sum([PS(idx).success]), numel(idx));
end
fprintf('FP_PATHS_DONE tag=%s n=%d 用时 %.0f s\n', tag, numel(PS), toc(tAll));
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
