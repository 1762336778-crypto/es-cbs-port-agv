function run_fp_esn12(i0, i1, tag)
% RUN_FP_ESN12  ES-CBS 在 N = 12 的 50 种子解，存 paths
%   表 XIII 的 N = 12 行只有 ES-CBS（其余四个方法在该工况无一成功），
%   为把该行也从 30 种子扩到 50 种子而写。
% 用法：run_fp_esn12(31,50,'a')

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

LV = 'low';  N = 12;  MAXT = 120;
cfg = th_config();

PS = repmat(blank_rec(), 1, 0);  PXY = {};  PTT = {};
fmat = fullfile(rd, sprintf('fp_esn12_%s.mat', tag));
flog = fullfile(rd, sprintf('fp_esn12_%s.log', tag));
if ~exist(flog,'file') || isempty(dir(flog))
    wlog(flog, '=== fp_esn12 tag=%s idx %d..%d ===\n', tag, i0, i1);
end
if exist(fmat,'file')
    try
        d = load(fmat);
        if isfield(d,'PS') && ~isempty(d.PS), PS=d.PS; PXY=d.PXY; PTT=d.PTT; end
    catch
    end
end
have = containers.Map('KeyType','char','ValueType','logical');
for k = 1:numel(PS), have(sprintf('%d|%s|%d|%s', PS(k).seed, PS(k).level, PS(k).N, PS(k).mode)) = true; end

tAll = tic;
for s = 1:numel(SEEDS)
    sd = SEEDS(s);
    key = sprintf('%d|%s|%d|escbs', sd, LV, N);
    if isKey(have, key), continue; end
    map = th_port_map(cfg, sd);
    tide = th_tide_gen(cfg, map, LV, N, struct('spreadSrc', true));
    o = struct('mode','escbs', 't0', tide.t0, 'max_time', MAXT);
    r = th_cbs_st_dir(cfg, map, tide.fleet, o);

    k = numel(PS)+1;
    rec = blank_rec();
    rec.seed=sd; rec.level=LV; rec.N=N; rec.mode='escbs';
    rec.success=logical(r.success);
    rec.E_phys=gf(r,'E_phys',NaN); rec.T_total=gf(r,'T_total',NaN);
    rec.makespan=gf(r,'makespan',NaN); rec.nodes=r.nodes;
    rec.n_conf=gf(r,'n_conflict',0); rec.n_yield=gf(r,'n_yield',0);
    rec.time=r.time; rec.timeout=logical(gf(r,'timeout',false)); rec.nPaths=0;
    PS(k)=rec;
    wxy={}; wtt={};
    if rec.success && isfield(r,'paths') && ~isempty(r.paths)
        nP=numel(r.paths); wxy=cell(1,nP); wtt=cell(1,nP);
        for q=1:nP
            if isstruct(r.paths{q}) && isfield(r.paths{q},'xy') && ~isempty(r.paths{q}.xy)
                wxy{q}=r.paths{q}.xy; wtt{q}=r.paths{q}.ttrace(:);
            end
        end
        PS(k).nPaths=numel(wxy);
    end
    PXY{k}=wxy; PTT{k}=wtt; %#ok<AGROW>
    have(key)=true;
    wlog(flog,'seed=%-4d N=12 escbs ok=%d E=%10.3f nd=%5d to=%d t=%7.2f np=%d\n', ...
         sd, rec.success, rec.E_phys/1e6, rec.nodes, rec.timeout, rec.time, PS(k).nPaths);
    save([fmat '.tmp'],'PS','PXY','PTT','SEEDS');
    movefile([fmat '.tmp'], fmat, 'f');
end
save(fmat,'PS','PXY','PTT','SEEDS');
fprintf('DONE tag=%s n=%d time=%.0f s\n', tag, numel(PS), toc(tAll));
end

function r = blank_rec()
r = struct('seed',0,'level','','N',0,'mode','','success',false, ...
           'E_phys',NaN,'T_total',NaN,'makespan',NaN,'nodes',0, ...
           'n_conf',0,'n_yield',0,'time',0,'timeout',false,'nPaths',0);
end
function v = gf(s,f,d)
if isfield(s,f) && ~isempty(s.(f)), v=s.(f); else, v=d; end
end
function wlog(f,varargin)
fid=fopen(f,'a','n','UTF-8'); if fid<0, return; end
fprintf(fid,varargin{:}); fclose(fid);
end
