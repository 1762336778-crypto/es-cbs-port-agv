function run_hetero_fleet(jobIdx, nJobs, maxSeeds, scens)
% RUN_HETERO_FLEET  异构车队 × 三种优先级来源（dpcr / fixed / random）网格实验
%
%   基座：modules\th_cbs_st_priofix.m（一字未改）。车队由 hetero_fleet_make.m 在
%   脚本层构造后传入。工况 low N=4 / mid N=8（th_tide_gen spreadSrc=true），
%   d_cross = 9.0，精确网格低层，max_time = 120 s，max_nodes = 2000。
%
% 用法（最多 3 路并行；stride 分片 + 断点续跑）：
%   matlab -batch "cd('<repo>'); run_hetero_fleet(1,3)"
%
% 产出
%   runs\hetero_w<k>.mat   PS 记录 + 逐车后验（CQ）+ META
%   runs\hetero_w<k>.log   逐行日志

if nargin < 1 || isempty(jobIdx), jobIdx = 1;  end
if nargin < 2 || isempty(nJobs),  nJobs  = 1;  end
if nargin < 3, maxSeeds = []; end
if nargin < 4 || isempty(scens), scens = {'H1','H2','H3','H2b'}; end

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');
if ~exist(rd, 'dir'), mkdir(rd); end

SEEDS = [7 11 19 23 31 37 41 43 47 53 59 61 67 71 73 79 83 89 97 101 ...
         103 107 109 113 127 131 137 139 149 151];
if ~isempty(maxSeeds), SEEDS = SEEDS(1:min(maxSeeds, numel(SEEDS))); end

CELLS  = {'low', 4; 'mid', 8};
PMODES = {'dpcr', 'fixed', 'random'};
MAXT   = 120;

cfg = th_config();
cfg.cbs.d_cross = 9.0;                     % 与主表同口径，运行时注入
assert(abs(cfg.cbs.d_safe   - 3.0) < 1e-12, 'd_safe 必须 3.0');
assert(abs(cfg.cbs.d_follow - 9.0) < 1e-12, 'd_follow 必须 9.0');
assert(cfg.cbs.max_nodes == 2000, 'max_nodes 必须 2000');
assert(abs(cfg.cbs.w_T) < 1e-12, 'w_T 必须为 0（主表口径）');

fmat = fullfile(rd, sprintf('hetero_w%d.mat', jobIdx));
flog = fullfile(rd, sprintf('hetero_w%d.log', jobIdx));
if ~exist(flog, 'file') || isempty(dir(flog))
    wlog(flog, '=== hetero worker %d/%d | 种子 %s | 场景 %s | d_cross=%.1f | max_time=%d ===\n', ...
         jobIdx, nJobs, mat2str(SEEDS), strjoin(scens,','), cfg.cbs.d_cross, MAXT);
end

PS = repmat(blank_rec(), 1, 0);
CQ = {};
if exist(fmat, 'file')
    try
        d = load(fmat);
        if isfield(d,'PS') && ~isempty(d.PS)
            PS = d.PS;  CQ = d.CQ;
            wlog(flog, '[resume] 已有 %d 条记录，续跑\n', numel(PS));
        end
    catch
        wlog(flog, '[resume] 旧文件不可读，从头跑\n');
    end
end
have = containers.Map('KeyType','char','ValueType','logical');
for k = 1:numel(PS)
    have(sprintf('%d|%s|%d|%s|%s', PS(k).seed, PS(k).level, PS(k).N, PS(k).scen, PS(k).prioMode)) = true;
end

tAll = tic;
mine = find(mod((1:numel(SEEDS)) - 1, nJobs) == (jobIdx - 1));
for s = mine
    sd  = SEEDS(s);
    map = th_port_map(cfg, sd);
    for ic = 1:size(CELLS,1)
        lv = CELLS{ic,1};  N = CELLS{ic,2};
        for isc = 1:numel(scens)
            scen = scens{isc};
            key0 = sprintf('%d|%s|%d|%s', sd, lv, N, scen);
            % 该 (seed,cell,scen) 的三臂是否都已完成
            done = true;
            for im = 1:numel(PMODES)
                if ~isKey(have, [key0 '|' PMODES{im}]), done = false; end
            end
            if done, continue; end

            [fleet, meta] = hetero_fleet_make(cfg, map, lv, N, sd, scen);
            for im = 1:numel(PMODES)
                key = [key0 '|' PMODES{im}];
                if isKey(have, key), continue; end
                o = struct('mode','escbs', 't0', meta.t0, 'max_time', MAXT, ...
                           'prioMode', PMODES{im}, 'prioSeed', sd);
                r = th_cbs_st_priofix(cfg, map, fleet, o);

                k = numel(PS) + 1;
                rec = blank_rec();
                rec.seed     = sd;
                rec.scen     = scen;
                rec.level    = lv;
                rec.N        = N;
                rec.prioMode = PMODES{im};
                rec.success  = logical(r.success);
                rec.E_phys   = gf(r,'E_phys',  NaN);
                rec.T_total  = gf(r,'T_total', NaN);
                rec.makespan = gf(r,'makespan',NaN);
                rec.nodes    = r.nodes;
                rec.n_conf   = gf(r,'n_conflict',0);
                rec.n_yield  = gf(r,'n_yield',   0);
                rec.time     = r.time;
                rec.timeout  = logical(gf(r,'timeout',false));
                rec.psum     = sum([fleet.S]);          % 车队载荷总量（口径核对用）
                PS(k) = rec;

                % ---- 逐车后验：真实质量 / 轮距 / 限速重算 E_phys 与 TARI ----
                cq = empty_carq(N);
                if rec.success && isfield(r,'paths') && ~isempty(r.paths)
                    for q = 1:numel(r.paths)
                        p = r.paths{q};
                        if ~isstruct(p) || ~isfield(p,'xy') || isempty(p.xy), continue; end
                        cfgq = cfg;
                        cfgq.agv.mass_empty = fleet(q).mass_empty;
                        cfgq.agv.track      = fleet(q).track;
                        cfgq.agv.v_max      = fleet(q).v_max;
                        [Eq, auxq] = th_path_energy(cfgq, map, p.xy, fleet(q).S, fleet(q).v_max);
                        aq  = th_path_audit(cfgq, map, p.xy, fleet(q).S);
                        wq  = wait_of(p, meta.t0(q), cfg.agv.v_max);
                        cq.S(q)      = fleet(q).S;
                        cq.cls{q}    = fleet(q).cls;
                        cq.mass(q)   = fleet(q).mass_true;
                        cq.E_pl(q)   = gf(p,'E_phys',NaN);   % 规划器口径（标称配置）
                        cq.E_het(q)  = Eq;                   % 逐车真值配置
                        cq.L(q)      = auxq.L;
                        cq.eta(q)    = aq.eta_max;
                        cq.nTari(q)  = aq.n_tari_viol;
                        cq.wait(q)   = wq.tot;
                        cq.wStart(q) = wq.start;
                        cq.wMid(q)   = wq.mid;
                    end
                end
                CQ{k} = cq; %#ok<AGROW>
                have(key) = true;

                wlog(flog, 'seed=%-4d %-4s %-5s N=%-2d %-6s ok=%d S=%-14s E=%9.3f T=%8.2f mk=%8.2f nd=%5d yl=%3d Ehet=%9.3f wmax=%7.2f t=%6.2f\n', ...
                     sd, scen, lv, N, PMODES{im}, rec.success, mat2str([fleet.S]), ...
                     rec.E_phys/1e6, rec.T_total, rec.makespan, rec.nodes, rec.n_yield, ...
                     sum(cq.E_het(~isnan(cq.E_het)))/1e6, max([0 cq.wait]), rec.time);

                save([fmat '.tmp'], 'PS', 'CQ', 'SEEDS', 'CELLS', 'PMODES', 'scens');
                movefile([fmat '.tmp'], fmat, 'f');
            end
        end
    end
    wlog(flog, '   [seed %d done, elapsed %.0f s]\n', sd, toc(tAll));
end

save(fmat, 'PS', 'CQ', 'SEEDS', 'CELLS', 'PMODES', 'scens');
fprintf('HETERO_DONE w%d n=%d 用时 %.0f s\n', jobIdx, numel(PS), toc(tAll));
end

% ---------------------------------------------------------------
function w = wait_of(p, t0, v)
% 单车等待时长：出发前推迟（ttrace(1) - t0）+ 途中零位移停顿之和
%   th_hold 的起点分支只平移时间轴、不插重复点，必须单列；途中分支插同位置点，可直接测。
t  = p.ttrace(:);  xy = p.xy;
if numel(t) ~= size(xy,1) || numel(t) < 2, w = struct('tot',0,'start',0,'mid',0); return; end
dxy = sqrt(sum(diff(xy,1,1).^2, 2));
dtt = diff(t);
mid = sum(dtt(dxy < 1e-9));
w = struct('tot', (t(1) - t0) + mid, 'start', t(1) - t0, 'mid', mid);
% 自检口径：网格低层每 3 m / 0.5 s ⇒ 纯行驶时长 = L/v = L/6，
%   故 (t(end)-t(1)) - L/v 应恒等于 mid（残差 <= 1e-9），报告里做一次全量核对。
end

function r = blank_rec()
r = struct('seed',0,'scen','','level','','N',0,'prioMode','','success',false, ...
           'E_phys',NaN,'T_total',NaN,'makespan',NaN,'nodes',0,'n_conf',0, ...
           'n_yield',0,'time',0,'timeout',false,'psum',0);
end

function c = empty_carq(N)
c = struct('S', {nan(1,N)}, 'cls', {repmat({''}, 1, N)}, 'mass', {nan(1,N)}, ...
           'E_pl', {nan(1,N)}, 'E_het', {nan(1,N)}, 'L', {nan(1,N)}, ...
           'eta', {nan(1,N)}, 'nTari', {zeros(1,N)}, ...
           'wait', {zeros(1,N)}, 'wStart', {zeros(1,N)}, 'wMid', {zeros(1,N)});
end

function v = gf(s, f, d)
if isfield(s,f) && ~isempty(s.(f)), v = s.(f); else, v = d; end
end

function wlog(flog, varargin)
fid = fopen(flog, 'a', 'n', 'UTF-8');
if fid > 0
    fprintf(fid, varargin{:});
    fclose(fid);
end
end
