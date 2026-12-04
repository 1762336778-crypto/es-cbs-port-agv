function export_fig17()
% EXPORT_FIG17  为图 17 导出「退化覆盖率增大时三策略的路径」（**不改任何既有模块**）
%
% 为什么不用「四个地面等级」：
%   P0275 明确写着「A grade-based comparison cannot separate the strategies, because the
%   route usually misses the patches」。实测也证实了这一点——四个等级的 E / L / 路径点数
%   完全相同（14446 kJ / 639 m / 214 点），三策略也完全相同。
%   原稿图 17 画出三条明显不同的路径，与这句话矛盾，因此改为按覆盖率 f 画。
%
% 口径（逐条复用 run_coverage.m）：
%   ① 干净图 → D 档（完整 UTEC）算名义路线 → 取**连续中段**覆盖 f
%   ② 只在脚本层改写 map.friction / hardness / base_cost 为 Grade-4 属性（μ=0.51、H=0.55、Cb=0.95）
%      **不动 elevation / slope**
%   ③ 按 AHP 公式重算 score
%   ④ 三策略：NT score=0；SF = w(1)*k1*(1-friction)；AHP = 上式
%   ⑤ 规划 th_astar_grid_exact(cost_terms 'D', eval_map = AHP 图)
%
% 输出：runs\fig17_cover.mat

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');

SEED = 7;
FS = [0.10 0.30 0.50];
MU_D = 0.51; HD_D = 0.55; CB_D = 0.95;

cfg0 = th_config();
mC = th_port_map(cfg0, SEED);
[sc, gc] = pick_stations(mC);
w = cfg0.terrain.w;

% 名义路线：干净图上按 D 档（完整 UTEC）规划
rNom = th_astar_grid_exact(cfg0, mC, sc, gc, 2, ...
       struct('cost_terms', 'D', 'max_wall', 120, 'eval_map', mC));
assert(rNom.success, '名义路线规划失败');
linNom = unique(path_lin(rNom.xy, mC), 'stable');
N = numel(linNom);
fprintf('名义路线覆盖 %d 格\n', N);

XY = cell(numel(FS), 3);
EE = zeros(numel(FS), 3);
LL = zeros(numel(FS), 3);
SC = cell(1, numel(FS));
DEG = cell(1, numel(FS));
map0 = mC;

for jf = 1:numel(FS)
    f = FS(jf);
    nDeg = round(f * N);
    map = mC;
    i0 = floor((N - nDeg)/2) + 1;
    idx = linNom(i0 : i0 + nDeg - 1);
    map.friction(idx)  = MU_D;
    map.hardness(idx)  = HD_D;
    map.base_cost(idx) = CB_D;
    map.score = w(1)*cfg0.terrain.k1*(1 - map.friction) + ...
                w(2)*cfg0.terrain.k2*(1 - map.hardness) + ...
                w(3)*map.base_cost;

    degMask = false(map.NR, map.NC);
    degMask(idx) = true;
    DEG{jf} = degMask;
    SC{jf} = map.score;

    mNT = map;  mNT.score = zeros(size(map.score));
    mSF = map;  mSF.score = w(1)*cfg0.terrain.k1*(1 - map.friction);
    maps = {mNT, mSF, map};

    for k = 1:3
        r = th_astar_grid_exact(cfg0, maps{k}, sc, gc, 2, ...
              struct('cost_terms', 'D', 'max_wall', 120, 'eval_map', map));
        if ~r.success
            fprintf('f=%.2f strat %d FAILED\n', f, k);
            continue;
        end
        XY{jf, k} = r.xy;
        EE(jf, k) = r.E_phys / 1e3;
        LL(jf, k) = r.L;
        fprintf('f=%.2f [%2d 格劣化] strat %d : E=%.1f kJ  L=%.1f m\n', ...
                f, nDeg, k, EE(jf, k), LL(jf, k));
    end
end

OB = double(map0.obstacle); d = map0.d; NR = map0.NR; NC = map0.NC;
save(fullfile(rd, 'fig17_cover.mat'), 'OB', 'SC', 'DEG', 'd', 'NR', 'NC', 'XY', 'EE', 'LL', 'FS');
fprintf('EXPORT_FIG17_DONE\n');
end

% ---------------- 局部函数（与 run_coverage.m 逐字相同） ----------------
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

function lin = path_lin(xy, map)
cc = max(1, min(map.NC, round(xy(:,1)/map.d)));
rr = max(1, min(map.NR, round(xy(:,2)/map.d)));
lin = rr + (cc-1)*map.NR;
end
