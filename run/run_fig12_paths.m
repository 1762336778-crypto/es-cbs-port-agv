function run_fig12_paths(seedIn, Sin)
% 图 12 用：等级 1 图上跑四种代价模型，保存路径坐标
% 口径与 run_table7exact50.m 完全一致
here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here,'modules'));
if nargin < 1 || isempty(seedIn), seedIn = 7; end
if nargin < 2 || isempty(Sin), Sin = 2; end

GR = struct('id',{1,2,3,4}, ...
  'mu',{[0.55 0.85],[0.50 0.78],[0.45 0.70],[0.40 0.62]}, ...
  'hard',{[0.70 1.00],[0.62 0.90],[0.52 0.77],[0.44 0.66]}, ...
  'slope',{[2 4],[4 6],[6 9],[8 12]}, 'npatch',{2,4,6,6});

cfg = th_config();
cfg.patch.n         = GR(1).npatch;
cfg.patch.mu        = GR(1).mu;
cfg.patch.hard      = GR(1).hard;
cfg.patch.slope_deg = GR(1).slope;

m = th_port_map(cfg, seedIn);
[sc, gc] = pick_stations(m);
tiers = {'A','B','C','D'};

fid = fopen('runs/_fig12paths.txt','w');
XY = cell(1,4); LL = nan(1,4); EE = nan(1,4);
for it = 1:4
    r = th_astar_grid_exact(cfg, m, sc, gc, Sin, ...
          struct('cost_terms',tiers{it},'max_wall',120,'eval_map',m));
    fprintf(fid,'tier %s : ok=%d L=%.1f E=%.2f kJ\n', tiers{it}, r.success, r.L, r.E_phys/1e3);
    if r.success && isfield(r,'xy'), XY{it} = r.xy; LL(it)=r.L; EE(it)=r.E_phys; end
end

% 地图与参数（供 Python 画图）
obst = double(m.obstacle);
sc_map = m.score;
d = m.d; NR = m.NR; NC = m.NC;
startW = [m.station(1).r, m.station(1).c];
% 站点坐标（世界系）
stS = [ (sc(2)-1)*d, (sc(1)-1)*d ];
stG = [ (gc(2)-1)*d, (gc(1)-1)*d ];
SEED = seedIn; S_LOAD = Sin; TIERS = tiers;

save('runs/fig12_paths.mat','XY','LL','EE','obst','sc_map','d','NR','NC','stS','stG','SEED','S_LOAD','TIERS');
fprintf(fid,'DONE\n'); fclose(fid);
end

function [sc, gc] = pick_stations(map)
sc = []; gc = [];
for k = 1:numel(map.station)
    if strcmp(map.station(k).name, 'S1'), sc = [map.station(k).r, map.station(k).c]; end
    if strcmp(map.station(k).name, 'D6'), gc = [map.station(k).r, map.station(k).c]; end
end
if ~isempty(sc), sc = freeify(map, sc); end
if ~isempty(gc), gc = freeify(map, gc); end
end

function rc = freeify(map, rc)
if ~map.obstacle(rc(1), rc(2)), return; end
NR = map.NR; NC = map.NC; bestd = inf; out = rc;
for dr = -8:8
    for dc = -8:8
        rr = rc(1)+dr; cc = rc(2)+dc;
        if rr<1||rr>NR||cc<1||cc>NC, continue; end
        if map.obstacle(rr,cc), continue; end
        dd = dr^2 + dc^2;
        if dd < bestd, bestd = dd; out = [rr cc]; end
    end
end
rc = out;
end
