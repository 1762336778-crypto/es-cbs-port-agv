function run_coverage50()
% RUN_COVERAGE50  劣化覆盖率扫描的 50 种子重跑（口径与 run_coverage.m 完全一致，只改种子数）
%
% 与 run_coverage.m 的差别**只有种子集**（30 → 50，前 30 个相同）：
%   * 名义路线两口径：mode 'A'（纯长度）与 mode 'D'（完整 UTEC，AHP 图）
%   * 劣化：取名义路线连续中段覆盖 f ∈ {0,0.10,0.20,0.30,0.50}，施加 Grade-4 属性
%     （μ=0.51、H=0.55、Cb=0.95），**不动 elevation / slope**，按 AHP 公式重算 score
%   * 三融合（NT/SF/AHP）+ 代价档 D + 精确低层 th_astar_grid_exact + K=5 + S=2 + S1→D6
%
% 输出（不覆盖既有 runs\table79_coverage.*）：
%   runs\cov50.mat   E/L/HIT/NDEG/OVER（每个 mode 一套）
%   runs\cov50.log   逐次求解日志（[COV] / [COV-SUM] 行）

here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here,'modules'));
outdir = fullfile(here,'runs');
if ~exist(outdir,'dir'), mkdir(outdir); end
stamp = datestr(now,'yyyy-mm-dd HH:MM:SS');  t_all = tic;

cfg0  = th_config();
SEEDS = seeds50();
nSeed = numel(SEEDS);
SEEDS30 = [7 11 19 23 31 37 41 43 47 53 59 61 67 71 73 79 83 89 97 101 ...
           103 107 109 113 127 131 137 139 149 151];
assert(isequal(SEEDS(1:30), SEEDS30), 'seeds50 的前 30 个必须与既有 30 种子集逐位相同');

FS    = [0 0.10 0.20 0.30 0.50];
nF    = numel(FS);
MODES = {'A','D'};
MLBL  = {'原设计：名义=A 档路线','修正：名义=D 档路线'};
assert(abs(cfg0.terrain.K - 5) < 1e-12, 'K 必须是 5');
MU_D = 0.51;  HD_D = 0.55;  CB_D = 0.95;

fl = fopen(fullfile(outdir,'cov50.log'),'w','n','UTF-8');
fprintf(fl,'# coverage sweep 50 seeds — run_coverage50.m / th_astar_grid_exact.m\n');
fprintf(fl,'# K=%.1f | S=2 | S1->D6 | %d seeds (first 30 == the 30-seed set) | tier D | degradation mu=%.2f H=%.2f Cb=%.2f\n', ...
        cfg0.terrain.K, nSeed, MU_D, HD_D, CB_D);
fprintf(fl,'# seeds: %s\n', mat2str(SEEDS));
fprintf(fl,'# elevation / slope NOT modified\n# started %s\n\n', stamp);

E    = cell(1,2);  L = cell(1,2);  HIT = cell(1,2);  NDEG = cell(1,2);
OVER = cell(1,2);
for m = 1:2
    E{m} = nan(nSeed,nF,3);  L{m} = nan(nSeed,nF,3);  HIT{m} = nan(nSeed,nF,3);
    NDEG{m} = zeros(nSeed,nF);  OVER{m} = nan(nSeed,1);
end

for isd = 1:nSeed
    sd = SEEDS(isd);
    cfgC = th_config();  cfgC.patch.n = 0;
    mC = th_port_map(cfgC, sd);
    [sc, gc] = pick_stations(mC);
    rNomA = th_astar_grid_exact(cfgC, mC, sc, gc, 2, ...
               struct('cost_terms','A','max_wall',120,'eval_map',mC));
    rNomD = th_astar_grid_exact(cfgC, mC, sc, gc, 2, ...
               struct('cost_terms','D','max_wall',120,'eval_map',mC));
    if ~(rNomA.success && rNomD.success), continue; end
    linA = unique(path_lin(rNomA.xy, mC), 'stable');
    linD = unique(path_lin(rNomD.xy, mC), 'stable');
    OVER{1}(isd) = numel(intersect(linA, linD));
    OVER{2}(isd) = OVER{1}(isd);

    for m = 1:2
        if m == 1, linNom = linA; else, linNom = linD; end
        N = numel(linNom);
        for jf = 1:nF
            f = FS(jf);
            nDeg = round(f * N);
            NDEG{m}(isd,jf) = nDeg;

            map = mC;
            degMask = false(map.NR*map.NC, 1);
            if nDeg > 0
                i0 = floor((N - nDeg)/2) + 1;
                idx = linNom(i0 : i0+nDeg-1);
                map.friction(idx) = MU_D;
                map.hardness(idx) = HD_D;
                map.base_cost(idx) = CB_D;
                w = cfg0.terrain.w;
                map.score = w(1)*cfg0.terrain.k1*(1 - map.friction) + ...
                            w(2)*cfg0.terrain.k2*(1 - map.hardness) + ...
                            w(3)*map.base_cost;
                degMask(idx) = true;
            end

            w = cfg0.terrain.w;
            mNT = map;  mNT.score = zeros(size(map.score));
            mSF = map;  mSF.score = w(1)*cfg0.terrain.k1*(1 - map.friction);
            maps = {mNT, mSF, map};
            for k = 1:3
                r = th_astar_grid_exact(cfg0, maps{k}, sc, gc, 2, ...
                      struct('cost_terms','D','max_wall',120,'eval_map',map));
                if ~r.success, continue; end
                E{m}(isd,jf,k) = r.E_phys;
                L{m}(isd,jf,k) = r.L;
                lin = unique(path_lin(r.xy, map));
                HIT{m}(isd,jf,k) = sum(degMask(lin));
            end
            fprintf(fl,'[COV] mode=%s seed=%d f=%.2f nDeg=%d/%d | NT=%.1f SF=%.1f AHP=%.1f kJ | hit NT/SF/AHP=%d/%d/%d\n', ...
                    MODES{m}, sd, f, nDeg, N, E{m}(isd,jf,1)/1e3, E{m}(isd,jf,2)/1e3, ...
                    E{m}(isd,jf,3)/1e3, HIT{m}(isd,jf,1), HIT{m}(isd,jf,2), HIT{m}(isd,jf,3));
        end
    end
    save(fullfile(outdir,'cov50.mat'), 'E','L','HIT','NDEG','OVER','SEEDS','FS','MODES');
    fprintf(fl,'   [seed %d/%d = %d done, elapsed %.1f s]\n', isd, nSeed, sd, toc(t_all));
    if mod(isd,5) == 0, fprintf('  ... seed %d/%d (%.1f s)\n', isd, nSeed, toc(t_all)); end
end

tstat = @(v) mean(v,'omitnan') / max(eps, std(v,0,'omitnan')/sqrt(sum(isfinite(v))));
for m = 1:2
    DP   = E{m}(:,:,3) - E{m}(:,:,2);
    SAV  = (E{m}(:,:,2) - E{m}(:,:,3)) ./ E{m}(:,:,2) * 100;
    SVNT = (E{m}(:,:,1) - E{m}(:,:,3)) ./ E{m}(:,:,1) * 100;
    fprintf(fl,'\n[COV-SUM] mode=%s overlapNom(mean)=%.1f\n', MODES{m}, mean(OVER{m},'omitnan'));
    for jf = 1:nF
        dp = DP(:,jf);
        fprintf(fl,'[COV-SUM] mode=%s f=%.2f | dE=%+.2f+-%.2f kJ (t=%+.2f, AHP better %d/%d) | saving=%+.3f+-%.3f%% | AHP vs NT=%+.3f+-%.3f%% | E_NT=%.1f kJ\n', ...
            MODES{m}, FS(jf), mean(dp,'omitnan')/1e3, std(dp,0,'omitnan')/1e3, tstat(dp), ...
            sum(dp<0), sum(isfinite(dp)), mean(SAV(:,jf),'omitnan'), std(SAV(:,jf),0,'omitnan'), ...
            mean(SVNT(:,jf),'omitnan'), std(SVNT(:,jf),0,'omitnan'), mean(E{m}(:,jf,1),'omitnan')/1e3);
    end
end
fprintf(fl,'\n# finished : %s  (total %.1f s)\n', datestr(now,'yyyy-mm-dd HH:MM:SS'), toc(t_all));
fclose(fl);
save(fullfile(outdir,'cov50.mat'), 'E','L','HIT','NDEG','OVER','SEEDS','FS','MODES');
fprintf('\nCOV50_DONE -> runs\\cov50.mat/.log  (%.1f s)\n', toc(t_all));
end

% ==================== 局部函数（与 run_coverage.m 逐字相同）====================
function lin = path_lin(xy, map)
cc = max(1, min(map.NC, round(xy(:,1)/map.d)));
rr = max(1, min(map.NR, round(xy(:,2)/map.d)));
lin = rr + (cc-1)*map.NR;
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
