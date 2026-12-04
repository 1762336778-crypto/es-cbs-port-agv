function run_t7_primitive(jobIdx, nJobs, nSeedMax)
% RUN_T7_PRIMITIVE  表 VII / 图 12 的【8 航向基元版】四模型消融
%
% 与 run_table7exact50.m 唯一差别：低层用 th_astar（8 航向基元）而非四邻域网格。
% 为使四个模型仍受控可比，侧翻惩罚关闭（w_tari = 0），安全硬判据关闭，
% 于是优化目标退化为纯 E_phys —— 与网格版口径一致（正文 §5.2.1 无侧翻成分）。
%
% 四个模型的实现（不改 th_cost，只改地图数据）：
%   A 路径长度 : cost_mode = 'geom'
%   B 仅电机   : score=0, slope_lon=0, elevation=常数  -> cos=1、无地形、无坡度
%   C 电机+坡度: score=0（坡度保留）
%   D 完整     : 地图原样
%
% 输出：runs/_t7prim/seed_XXX.txt（逐种子，供并行合并）

if nargin < 1 || isempty(jobIdx), jobIdx = 1; end
if nargin < 2 || isempty(nJobs),  nJobs  = 1; end
if nargin < 3 || isempty(nSeedMax), nSeedMax = 50; end

here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here,'modules'));
od = fullfile(here,'runs','_t7prim');
if ~exist(od,'dir'), mkdir(od); end

GR = struct('mu',[0.55 0.85], 'hard',[0.70 1.00], 'slope',[2 4], 'npatch',2);
cfg = th_config();
cfg.patch.n         = GR.npatch;
cfg.patch.mu        = GR.mu;
cfg.patch.hard      = GR.hard;
cfg.patch.slope_deg = GR.slope;
cfg.safety.w_tari   = 0;            % 关闭侧翻惩罚

SEEDS = seeds50();
nUse  = min(nSeedMax, numel(SEEDS));
mine  = jobIdx:nJobs:nUse;
tiers = {'A','B','C','D'};

logf = fullfile(od, sprintf('job_%02d.log', jobIdx));
fl = fopen(logf,'a');
fprintf(fl, '=== job %d/%d started %s\n', jobIdx, nJobs, datestr(now));

t_all = tic;
for isd = mine
    sd = SEEDS(isd);
    outf = fullfile(od, sprintf('seed_%03d.txt', sd));
    if exist(outf,'file'), continue; end        % 断点续跑

    m0 = th_port_map(cfg, sd);
    [sc, gc] = pick_stations(m0);

    % ---- 四张地图变体 ----
    mV = cell(1,4);
    mV{1} = m0;                                             % A: 用 cost_mode=geom
    mB = m0; mB.score = zeros(size(m0.score));
    mB.slope_lon = zeros(size(m0.slope_lon));
    mB.elevation = zeros(size(m0.elevation));
    mV{2} = mB;                                             % B: 仅电机
    mC = m0; mC.score = zeros(size(m0.score));
    mV{3} = mC;                                             % C: 电机+坡度
    mV{4} = m0;                                             % D: 完整

    rows = {};
    for iS = 1:3
        S = iS - 1;
        for it = 1:4
            o = struct('w_h', 1.0, 'safety', false, 'degrade', true, ...
                       'verbose', false, 'max_wall', 120);
            if it == 1, o.cost_mode = 'geom'; else, o.cost_mode = 'utec'; end
            t0 = tic;
            r = th_astar(cfg, mV{it}, sc, gc, S, o);
            el = toc(t0);
            if r.success
                L = path_len(r.xy);
                % ★ 评估一律回到【原始地图】，否则换权重会同时换掉度量口径
                Eeval = th_path_energy(cfg, m0, r.xy, S);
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
fprintf(fl, '=== job %d finished (%.0f s)\n', jobIdx, toc(t_all));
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
