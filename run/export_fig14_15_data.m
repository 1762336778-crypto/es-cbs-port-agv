function export_fig14_15_data(seedIn, levIn, Sin)
% 为图 14（路径对比）和图 15（沿路径 TARI）导出数据
%
% 口径与 run_tari_band.m 完全一致：
%   干净图（cfg.patch.n = 0）→ 名义路线 → 带 = 该路线经过的可通行格
%   → 只改 map.slope_lat(band) = deg2rad(严酷度)，统一正向
%   两臂：关*（w_tari=0, safety=false）与 开（safety=true, w_tari=4）
%
% 逐点 TARI 用与 th_path_audit_v2 的 eta_of 同一公式：
%   eta = 2*hcg*(g*tan(slat) + alat) / (track*g*cos(slon))

if nargin < 1 || isempty(seedIn), seedIn = 7;   end
if nargin < 2 || isempty(levIn),  levIn  = 25;  end
if nargin < 3 || isempty(Sin),    Sin    = 2;   end

here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here,'modules'));

cfg = th_config();
cfg.patch.n = 0;                      % 干净图，无斑块
m0 = th_port_map(cfg, seedIn);
[sc, gc] = pick_stations(m0);

% ---- 名义路线 ----
oN = struct('safety', false, 'w_h', 1.5, 'max_expand', 200000, ...
            'verbose', false, 'w_tari', 0);
cfgN = cfg; cfgN.safety.w_tari = 0;
r0 = th_astar(cfgN, m0, sc, gc, Sin, oN);
if ~r0.success, error('nominal route failed'); end

% ---- 劣化带 ----
band = false(m0.NR, m0.NC);
cc = min(max(round(r0.xy(:,1)/m0.d), 1), m0.NC);
rr = min(max(round(r0.xy(:,2)/m0.d), 1), m0.NR);
band(sub2ind([m0.NR m0.NC], rr, cc)) = true;
band = band & ~m0.obstacle;

mB = m0;
mB.slope_lat(band) = deg2rad(levIn);   % 只改横向坡度，统一正向

% ---- 两臂 ----
arms = {'off0','on'; 0, 1};
XY = cell(1,2); ETA = cell(1,2); PK = nan(1,2); OK = false(1,2);
for k = 1:2
    cfgA = cfg;  oA = struct('w_h', 1.5, 'max_expand', 200000, 'verbose', false);
    if k == 1
        cfgA.safety.w_tari = 0;  oA.safety = false;
    else
        oA.safety = true;
    end
    r = th_astar(cfgA, mB, sc, gc, Sin, oA);
    OK(k) = r.success;
    if ~r.success, continue; end
    XY{k} = r.xy;

    % 逐点 alat：优先用规划器 atrace，长度不匹配时退化为几何中心差分
    N = size(r.xy, 1);
    if isfield(r,'atrace') && numel(r.atrace) == N
        alat = abs(r.atrace(:));
    else
        v = cfg.agv.v_max;  alat = zeros(N,1);
        if N >= 3
            d2 = diff(r.xy,2);
            ds = vecnorm(diff(r.xy),2,2);
            kap = [0; abs(d2(:,1).*diff(r.xy(2:end,2)) - d2(:,2).*diff(r.xy(2:end,1))) ./ max(ds(2:end).^3, eps); 0];
            alat = v^2 * kap;
        end
    end

    % 逐点坡度
    lin = (rr' * 0) + 0;  % 占位，下面逐点算
    ccp = min(max(round(r.xy(:,1)/m0.d), 1), m0.NC);
    rrp = min(max(round(r.xy(:,2)/m0.d), 1), m0.NR);
    linp = rrp + (ccp - 1) * m0.NR;
    slat = mB.slope_lat(linp);
    slon = mB.slope_lon(linp);

    g0 = cfg.agv.g;  hcg = cfg.agv.h_cg0 + Sin*cfg.agv.dh_cg;
    cos_lon = max(cos(slon), 0.2);
    eta = 2*hcg*(g0*tan(slat) + alat) ./ (cfg.agv.track * g0 .* cos_lon);
    ETA{k} = eta(:);  PK(k) = max(eta);
end

% ---- 保存 ----
obst = double(m0.obstacle);  sc_map = m0.score;  d = m0.d;
stS = [(sc(2)-1)*d, (sc(1)-1)*d];
stG = [(gc(2)-1)*d, (gc(1)-1)*d];
bandMask = double(band);
Q = cfg.safety.Q;
LEV = levIn;  SEED = seedIn;  S_LOAD = Sin;  ARC = arms(1,:);

save('runs/fig14_15_data.mat', 'XY','ETA','PK','OK','obst','sc_map','bandMask', ...
     'd','stS','stG','Q','LEV','SEED','S_LOAD');
fid = fopen('runs/_fig14_15.txt','w');
fprintf(fid, 'seed=%d lev=%d S=%d\n', seedIn, levIn, Sin);
for k = 1:2
    fprintf(fid, 'arm %s: ok=%d N=%d peak=%.4f\n', arms{1,k}, OK(k), ...
            size(XY{k},1), PK(k));
end
fprintf(fid,'DONE\n'); fclose(fid);
end

function [sc, gc] = pick_stations(map)
sc = []; gc = [];
for k = 1:numel(map.station)
    if strcmp(map.station(k).name, 'S1'), sc = [map.station(k).r, map.station(k).c]; end
    if strcmp(map.station(k).name, 'D6'), gc = [map.station(k).r, map.station(k).c]; end
end
end
