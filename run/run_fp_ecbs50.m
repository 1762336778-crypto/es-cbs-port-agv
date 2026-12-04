function run_fp_ecbs50(i0, i1, tag)
% RUN_FP_ECBS50  50 种子 × {N=4, N=8} 的 ECBS 解，并把每车 paths 落盘
%
% ECBS 定义（与 run_ecbs_path.m / pick_and_run_ecbs.m 一致）：
%     mode = 'escbs'（使 isE 为真 → 启用 ECBS focal 排序）
%     useBias = false, allowYield = false（无优先级偏置、无让行）
%   这与 ES-CBS 只差让行算子与优先级偏置，正是 Table XI 用来隔离这两项的那一臂。
%
% 为什么只跑 N = 4 / 8：
%   N = 12 时 ECBS 在 50 个种子上无一成功（每次 120 s 超时），分解无对象；
%   Table XIII 的 N = 12 行也只有 ES-CBS。
%
% 输出
%   runs\fp_ecbs50_<tag>.mat   PS + PXY/PTT
%   runs\fp_ecbs50_<tag>.log   逐记录日志
%
% 用法：matlab -batch "run_fp_ecbs50(1,50,'a')"

if nargin < 1 || isempty(i0), i0 = 1; end
if nargin < 2 || isempty(i1), i1 = 50; end
if nargin < 3 || isempty(tag), tag = 'a'; end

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

CELLS = {'low', 4; 'mid', 8};
MAXT  = 120;
cfg = th_config();

PS = repmat(blank_rec(), 1, 0);  PXY = {};  PTT = {};

fmat = fullfile(rd, sprintf('fp_ecbs50_%s.mat', tag));
flog = fullfile(rd, sprintf('fp_ecbs50_%s.log', tag));
if ~exist(flog, 'file') || isempty(dir(flog))
    wlog(flog, '=== fp_ecbs50 tag=%s  seed idx %d..%d (%d 个) ===\n', tag, i0, i1, numel(SEEDS));
end

if exist(fmat, 'file')
    try
        d = load(fmat);
        if isfield(d, 'PS') && ~isempty(d.PS)
            PS = d.PS;  PXY = d.PXY;  PTT = d.PTT;
            wlog(flog, '[resume] 已有 %d 条记录\n', numel(PS));
        end
    catch
        wlog(flog, '[resume] 旧文件不可读，从头跑\n');
    end
end
have = containers.Map('KeyType','char','ValueType','logical');
for k = 1:numel(PS)
    have(sprintf('%d|%s|%d', PS(k).seed, PS(k).level, PS(k).N)) = true;
end

tAll = tic;
for s = 1:numel(SEEDS)
    sd = SEEDS(s);
    map = th_port_map(cfg, sd);
    for ic = 1:size(CELLS,1)
        lv = CELLS{ic,1};  N = CELLS{ic,2};
        key = sprintf('%d|%s|%d', sd, lv, N);
        if isKey(have, key), continue; end
        tide = th_tide_gen(cfg, map, lv, N, struct('spreadSrc', true));
        opt = struct('mode','escbs', 't0', tide.t0, 'max_time', MAXT, ...
                     'useBias', false, 'allowYield', false);
        r = th_cbs_st_dir(cfg, map, tide.fleet, opt);

        k = numel(PS) + 1;
        rec = blank_rec();
        rec.seed = sd;  rec.level = lv;  rec.N = N;  rec.mode = 'ecbs';
        rec.success = logical(r.success);
        rec.E_phys  = gf(r,'E_phys',NaN);
        rec.T_total = gf(r,'T_total',NaN);
        rec.makespan= gf(r,'makespan',NaN);
        rec.nodes   = r.nodes;
        rec.n_conf  = gf(r,'n_conflict',0);
        rec.n_yield = gf(r,'n_yield',0);
        rec.time    = r.time;
        rec.timeout = logical(gf(r,'timeout',false));
        rec.nPaths  = 0;
        PS(k) = rec;

        wxy = {}; wtt = {};
        if rec.success && isfield(r,'paths') && ~isempty(r.paths)
            nP = numel(r.paths);
            wxy = cell(1,nP);  wtt = cell(1,nP);
            for q = 1:nP
                if isstruct(r.paths{q}) && isfield(r.paths{q},'xy') && ~isempty(r.paths{q}.xy)
                    wxy{q} = r.paths{q}.xy;
                    wtt{q} = r.paths{q}.ttrace(:);
                end
            end
            PS(k).nPaths = numel(wxy);
        end
        PXY{k} = wxy;  PTT{k} = wtt; %#ok<AGROW>
        have(key) = true;

        wlog(flog, 'seed=%-4d %-5s N=%-3d ecbs ok=%d E=%10.3f T=%8.2f mk=%8.2f nd=%5d np=%d t=%7.2f\n', ...
             sd, lv, N, rec.success, rec.E_phys/1e6, rec.T_total, rec.makespan, rec.nodes, PS(k).nPaths, rec.time);
        save([fmat '.tmp'], 'PS','PXY','PTT','SEEDS','CELLS');
        movefile([fmat '.tmp'], fmat, 'f');
    end
    wlog(flog, '   [seed %d done, elapsed %.0f s]\n', sd, toc(tAll));
end

save(fmat, 'PS','PXY','PTT','SEEDS','CELLS');
fprintf('ECBS n=%d  ok=%d  time=%.0f s\n', numel(PS), sum([PS.success]), toc(tAll));
fprintf('FP_ECBS50_DONE tag=%s\n', tag);
end

function r = blank_rec()
r = struct('seed',0,'level','','N',0,'mode','','success',false, ...
           'E_phys',NaN,'T_total',NaN,'makespan',NaN,'nodes',0, ...
           'n_conf',0,'n_yield',0,'time',0,'timeout',false,'nPaths',0);
end

function v = gf(s, f, d)
if isfield(s,f) && ~isempty(s.(f)), v = s.(f); else, v = d; end
end

function wlog(f, varargin)
fid = fopen(f, 'a', 'n', 'UTF-8');
if fid < 0, return; end
fprintf(fid, varargin{:});
fclose(fid);
end
