function run_ahp_weight_sensitivity(jobIdx, nJobs)
% RUN_AHP_WEIGHT_SENSITIVITY  AHP 权重扰动敏感性（答 R1-3 / R2-4 / R7-9）—— 并行 worker
%
% 低层：th_astar_grid_exact（精确最短路，代价档 D）；地图等级 4；S=2；S1→D6
% 种子：30 个互质种子（与 run_multiseed30_exact.m 同一集合）
% 基准权重：w = [0.400 0.400 0.200]（μ / H / Cb）
%
% 三类扰动（共 111 组权重：1 基准 + 9 单因子 ±30% + 1 等权 + 100 Dirichlet）：
%   ① 单因子 ±30%：w_i × {0.7, 1.0, 1.3}（i = 1,2,3），其余按比例 → 全向量归一化
%   ② 随机：Dirichlet(α = w0×50)，100 组；rng 固定 20261116
%   ③ 等权：[1/3 1/3 1/3]
%
% 关键口径（与 run_exact.m 的三融合对照一致）：
%   * 只改 map.score（AHP 评分层），**不动 friction / hardness / base_cost / elevation / slope**；
%   * 搜索用扰动后的 score 图，E_phys 一律用 `opt.eval_map = 基准 AHP 图` 评估
%     —— 否则"换权重"会同时换掉度量能量的地形修正因子，比较就不可比；
%   * 另记 E_own（在扰动图自身 score 上评估的能量）作附录交叉核对。
%
% 并行用法：
%   for k=1:6, matlab -batch "run_ahp_weight_sensitivity(k,6)" & end
%   matlab -batch "run_ahp_weight_sens_report"
% 串行用法：matlab -batch "run_ahp_weight_sensitivity"
%
% 只写 runs\，不写 draft\。

if nargin < 1 || isempty(jobIdx), jobIdx = 1; end
if nargin < 2 || isempty(nJobs),  nJobs  = 1; end

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');
od = fullfile(rd, '_ahp_sens');
if ~exist(rd, 'dir'), mkdir(rd); end
if ~exist(od, 'dir'), mkdir(od); end

cfg = th_config();
cfg.patch.n         = 6;
cfg.patch.mu        = [0.40 0.62];
cfg.patch.hard      = [0.44 0.66];
cfg.patch.slope_deg = [8 12];

SEEDS = [7 11 19 23 31 37 41 43 47 53 59 61 67 71 73 79 83 89 97 101 ...
         103 107 109 113 127 131 137 139 149 151];
S0 = 2;
[W, GLAB, GGRP] = build_weights();
nG = size(W, 1);

% 每个 worker 都把权重表写一份，report 端核对逐位一致（防止并行各算各的）
wf = fullfile(od, sprintf('weights_%02d.txt', jobIdx));
fw = fopen(wf, 'w', 'n', 'UTF-8');
for i = 1:nG
    fprintf(fw, '%d\t%s\t%.12g\t%.12g\t%.12g\n', i, GGRP{i}, W(i,1), W(i,2), W(i,3));
end
fclose(fw);

mine = jobIdx:nJobs:numel(SEEDS);
doneSeed = read_done_seeds(od);
mine = mine(~ismember(SEEDS(mine), doneSeed));
pf = fullfile(od, sprintf('part_%02d.txt', jobIdx));
fa = fopen(pf, 'a', 'n', 'UTF-8');
fprintf(fa, '# part %d/%d | nJobs=%d | seeds=%s | matlab=%s | started %s\n', ...
        jobIdx, nJobs, nJobs, mat2str(SEEDS(mine)), version, datestr(now, 'yyyy-mm-dd HH:MM:SS'));
fclose(fa);

fprintf('worker %d/%d : %d seeds x %d weight groups = %d solves\n', ...
        jobIdx, nJobs, numel(mine), nG, numel(mine)*nG);

tAll = tic;
for isd = mine
    seed = SEEDS(isd);
    map = th_port_map(cfg, seed);
    [sc, gc] = pick_stations(map);
    mu = map.friction;  Hd = map.hardness;  Cb = map.base_cost;

    % 校验：按 AHP 公式重算的 score 必须与 th_port_map 内建的逐位一致
    s0 = W(1,1)*cfg.terrain.k1*(1-mu) + W(1,2)*cfg.terrain.k2*(1-Hd) + W(1,3)*Cb;
    dS = max(abs(s0(:) - map.score(:)));

    E = nan(nG,1); Eown = nan(nG,1); L = nan(nG,1); ETA = nan(nG,1); NEX = nan(nG,1);
    OK = false(nG,1); EXP = nan(nG,1); TC = nan(nG,1);
    RT = cell(nG,1);
    fa = fopen(pf, 'a', 'n', 'UTF-8');
    fprintf(fa, 'MAP\t%d\t%d\t%d\t%.6g\t%.6g\t%d\t%d\n', seed, sc(1), sc(2), gc(1), gc(2), ...
            map.NR, map.NC);
    fprintf(fa, 'CHK\t%d\t%.3e\n', seed, dS);
    fclose(fa);

    for ig = 1:nG
        m = map;                                  % 结构体按值传递 → 只改副本
        m.score = W(ig,1)*cfg.terrain.k1*(1-mu) + W(ig,2)*cfg.terrain.k2*(1-Hd) + W(ig,3)*Cb;
        o = struct('cost_terms', 'D', 'max_wall', 120, 'eval_map', map);
        t0 = tic;
        r = th_astar_grid_exact(cfg, m, sc, gc, S0, o);
        TC(ig) = toc(t0);
        if r.success
            OK(ig) = true;  E(ig) = r.E_phys;  L(ig) = r.L;  EXP(ig) = r.expanded;
            [Eown(ig), ~] = th_path_energy(cfg, m, r.xy, S0);
            [ETA(ig), NEX(ig)] = grid_tari(cfg, m, r.xy, S0);
            RT{ig} = routeCells(m, r.xy);
        end
    end
    % 路线差异（对称差格数，相对基准组 1）
    ND = nan(nG,1);
    if ~isempty(RT{1})
        for ig = 1:nG
            if ~isempty(RT{ig})
                ND(ig) = numel(setxor(RT{1}, RT{ig}));
            end
        end
    end
    fa = fopen(pf, 'a', 'n', 'UTF-8');
    for ig = 1:nG
        fprintf(fa, 'RUN\t%d\t%d\t%d\t%.10g\t%.10g\t%.10g\t%.10g\t%.10g\t%.10g\t%.10g\t%.10g\n', ...
                seed, ig, OK(ig), E(ig), Eown(ig), L(ig), ETA(ig), NEX(ig), ND(ig), EXP(ig), TC(ig));
    end
    fclose(fa);
    fprintf('  seed %3d done (%.1f s) | base E=%.1f kJ | dScore=%.2e\n', ...
            seed, toc(tAll), E(1)/1e3, dS);
end
fprintf('part %d done -> %s (%.1f s)\n', jobIdx, pf, toc(tAll));
end

% ==================== 已完成种子（断点续跑 / 多 worker 去重）====================
function done = read_done_seeds(od)
done = [];
fs = dir(fullfile(od, 'part_*.txt'));
for i = 1:numel(fs)
    txt = fileread(fullfile(od, fs(i).name));
    lines = regexp(txt, '\r?\n', 'split');
    for j = 1:numel(lines)
        L = lines{j};
        if numel(L) > 4 && strncmp(L, 'RUN', 3)
            p = strsplit(L, sprintf('\t'));
            if numel(p) >= 4, done(end+1) = str2double(p{2}); end %#ok<AGROW>
        end
    end
end
done = unique(done);
end

% ==================== 权重表 ====================
function [W, GLAB, GGRP] = build_weights()
w0 = [0.400 0.400 0.200];
W = w0; GLAB = {'base'}; GGRP = {'base'};
nm = {'mu', 'H', 'Cb'};
fs = [0.7 1.0 1.3];
for i = 1:3
    for f = fs
        w = w0; w(i) = w0(i)*f; w = w/sum(w);
        W = [W; w];                                    %#ok<AGROW>
        GLAB{end+1} = sprintf('w_%s x%.1f', nm{i}, f); %#ok<AGROW>
        GGRP{end+1} = 'single';                        %#ok<AGROW>
    end
end
W = [W; [1/3 1/3 1/3]];  GLAB{end+1} = 'equal';  GGRP{end+1} = 'equal';
% Dirichlet(alpha = w0*50)，rng 固定
rng(20261116, 'twister');
alpha = w0 * 50;
G = gamrnd(repmat(alpha, 100, 1), 1);
D = G ./ sum(G, 2);
for i = 1:100
    W = [W; D(i,:)];                                  %#ok<AGROW>
    GLAB{end+1} = sprintf('dir%03d', i);              %#ok<AGROW>
    GGRP{end+1} = 'dirichlet';                        %#ok<AGROW>
end
end

% ==================== 网格低层的 TARI（无弧段 ⇒ 离心项为 0）====================
function [eta, nex] = grid_tari(cfg, map, xy, S)
% 与 th_astar_grid_tari.m 的口径一致：eta = 2*hcg*tan(theta_lat)/(Ttr*cos(theta_lon))，a_lat=0
hcg = cfg.agv.h_cg0 + S*cfg.agv.dh_cg;
Ttr = cfg.agv.track;
cc = max(1, min(map.NC, round(xy(:,1)/map.d)));
rr = max(1, min(map.NR, round(xy(:,2)/map.d)));
lin = rr + (cc-1)*map.NR;
cl = cos(map.slope_lon(lin));  cl(cl < 0.2) = 0.2;
etaV = 2*hcg*tan(map.slope_lat(lin))./(Ttr*cl);
eta = max(etaV);
nex = sum(etaV > cfg.safety.Q);
end

function v = routeCells(map, xy)
cc = max(1, min(map.NC, round(xy(:,1)/map.d)));
rr = max(1, min(map.NR, round(xy(:,2)/map.d)));
v = unique(rr + (cc-1)*map.NR);
end

% ==================== 工具 ====================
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
