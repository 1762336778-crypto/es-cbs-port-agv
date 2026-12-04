function run_t7_primitive_g(jobIdx, nJobs, nSeedMax, gradeId)
% RUN_T7_PRIMITIVE_G  表 VII 的 8 航向基元版四模型消融【指定地面等级】
%
% 与 run_t7_primitive.m 同一口径，只把地面等级做成参数。
% 等级参数取自表 V：斑块数 / μ / H / 坡度
%
% 输入
%   jobIdx   本 worker 编号（1..nJobs）
%   nJobs    worker 总数
%   nSeedMax 只跑前 nSeedMax 个种子（断点续跑）
%   gradeId  地面等级 1..4（默认 4）
%
% 输出：runs/_t7prim_g<gradeId>/seed_XXX.txt
%   每行：seed payload tier success E_phys(J) L(m) time(s)

if nargin < 1 || isempty(jobIdx),  jobIdx  = 1; end
if nargin < 2 || isempty(nJobs),   nJobs   = 1; end
if nargin < 3 || isempty(nSeedMax),nSeedMax= 50; end
if nargin < 4 || isempty(gradeId), gradeId = 4; end

here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here,'modules'));
od = fullfile(here,'runs',sprintf('_t7prim_g%d', gradeId));
if ~exist(od,'dir'), mkdir(od); end

% ---- 表 V 的四种地面条件 ----
GR = struct('mu',    {[0.55 0.85],[0.50 0.78],[0.45 0.70],[0.40 0.62]}, ...
            'hard',  {[0.70 1.00],[0.62 0.90],[0.52 0.77],[0.44 0.66]}, ...
            'slope', {[2 4],[4 6],[6 9],[8 12]}, ...
            'npatch',{2,4,6,6});

cfg = th_config();
cfg.patch.n         = GR(gradeId).npatch;
cfg.patch.mu        = GR(gradeId).mu;
cfg.patch.hard      = GR(gradeId).hard;
cfg.patch.slope_deg = GR(gradeId).slope;
cfg.safety.w_tari   = 0;            % 与等级 1 一致：消融不含侧翻惩罚

SEEDS = seeds50();
nUse  = min(nSeedMax, numel(SEEDS));
mine  = jobIdx:nJobs:nUse;
tiers = {'A','B','C','D'};

logf = fullfile(od, sprintf('job_%02d.log', jobIdx));
fl = fopen(logf,'a');
fprintf(fl, '=== grade %d job %d/%d started %s\n', gradeId, jobIdx, nJobs, datestr(now));

t_all = tic;
for isd = mine
    sd = SEEDS(isd);
    outf = fullfile(od, sprintf('seed_%03d.txt', sd));
    if exist(outf,'file'), continue; end        % 断点续跑

    m0 = th_port_map(cfg, sd);
    [sc, gc] = pick_stations(m0);

    mB = m0; mB.score = zeros(size(m0.score));
    mB.slope_lon = zeros(size(m0.slope_lon));
    mB.elevation = zeros(size(m0.elevation));
    mC = m0; mC.score = zeros(size(m0.score));
    mV = {m0, mB, mC, m0};

    rows = {};
    for iS = 1:3
        S = iS - 1;
        for it = 1:4
            o = struct('w_h', 1.0, 'safety', false, 'degrade', true, ...
                       'verbose', false, 'max_wall', 180);
            if it == 1, o.cost_mode = 'geom'; else, o.cost_mode = 'utec'; end
            t0 = tic;
            r = th_astar(cfg, mV{it}, sc, gc, S, o);
            el = toc(t0);
            if r.success
                L = path_len(r.xy);
                Eeval = th_path_energy(cfg, m0, r.xy, S);   % 评估回原始地图
                rows{end+1} = sprintf('%d %d %s %d %.6f %.6f %.3f', ...
                    sd, S, tiers{it}, 1, Eeval, L, el); %#ok<AGROW>
            else
                rows{end+1} = sprintf('%d %d %s %d NaN NaN %.3f', ...
                    sd, S, tiers{it}, 0, el); %#ok<AGROW>
            end
        end
    end
    fidw = fopen(outf,'w');
    for k = 1:numel(rows), fprintf(fidw,'%s\n', rows{k}); end
    fclose(fidw);
    fprintf(fl, 'seed %d done (%.0f s)\n', sd, toc(t_all));
end
fprintf(fl, '=== grade %d job %d finished (%.0f s)\n', gradeId, jobIdx, toc(t_all));
fclose(fl);
end

function L = path_len(xy)
if isempty(xy), L = NaN; return; end
L = sum(sqrt(sum(diff(xy).^2, 2)));
end

function [sc, gc] = pick_stations(map)
sc = []; gc = [];
for k = 1:numel(map.station)
    if strcmp(map.station(k).name, 'S1'), sc = [map.station(k).r, map.station(k).c]; end
    if strcmp(map.station(k).name, 'D6'), gc = [map.station(k).r, map.station(k).c]; end
end
end
