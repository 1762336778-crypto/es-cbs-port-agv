function run_fig12_paths_prim(seedIn, Sin)
% 图 12（基元版）用：在 8 航向基元上跑四种代价模型，保存路径
% 与 run_t7_primitive.m 完全同一口径：w_h=1.0、safety=false、w_tari=0、评估回原始地图
here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here,'modules'));
if nargin < 1 || isempty(seedIn), seedIn = 7; end
if nargin < 2 || isempty(Sin), Sin = 2; end

cfg = th_config();
cfg.patch.n = 2; cfg.patch.mu = [0.55 0.85]; cfg.patch.hard = [0.70 1.00];
cfg.patch.slope_deg = [2 4];
cfg.safety.w_tari = 0;

m0 = th_port_map(cfg, seedIn);
[sc, gc] = pick_stations(m0);

mB = m0; mB.score = zeros(size(m0.score));
mB.slope_lon = zeros(size(m0.slope_lon));
mB.elevation = zeros(size(m0.elevation));
mC = m0; mC.score = zeros(size(m0.score));
mV = {m0, mB, mC, m0};
tiers = {'A','B','C','D'};

fid = fopen('runs/_fig12prim.txt','w');
XY = cell(1,4); LL = nan(1,4); EE = nan(1,4);
for it = 1:4
    o = struct('w_h', 1.0, 'safety', false, 'degrade', true, 'verbose', false, 'max_wall', 300);
    if it == 1, o.cost_mode = 'geom'; else, o.cost_mode = 'utec'; end
    r = th_astar(cfg, mV{it}, sc, gc, Sin, o);
    if r.success
        E = th_path_energy(cfg, m0, r.xy, Sin);
        L = sum(sqrt(sum(diff(r.xy).^2, 2)));
        XY{it} = r.xy; LL(it) = L; EE(it) = E;
        fprintf(fid, '%s ok L=%.1f E=%.2f kJ\n', tiers{it}, L, E/1e3);
    else
        fprintf(fid, '%s FAILED\n', tiers{it});
    end
end

obst = double(m0.obstacle); sc_map = m0.score; d = m0.d;
stS = [(sc(2)-1)*d, (sc(1)-1)*d];
stG = [(gc(2)-1)*d, (gc(1)-1)*d];
save('runs/fig12_paths_prim.mat','XY','LL','EE','obst','sc_map','d', ...
     'stS','stG','seedIn','Sin','tiers');
fprintf(fid,'DONE\n'); fclose(fid);
end

function [sc, gc] = pick_stations(map)
sc = []; gc = [];
for k = 1:numel(map.station)
    if strcmp(map.station(k).name, 'S1'), sc = [map.station(k).r, map.station(k).c]; end
    if strcmp(map.station(k).name, 'D6'), gc = [map.station(k).r, map.station(k).c]; end
end
end
