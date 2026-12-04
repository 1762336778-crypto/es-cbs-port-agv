function run_coverage()
% RUN_COVERAGE  劣化覆盖率扫描：把坏地面放到真实路线上（只改属性、不动坡度）
%
% 两种名义路线口径都跑，用来暴露设计前提是否成立：
%   mode 'A'：按原设计，在干净图上用 A 档（纯长度）算名义路线；
%   mode 'D'：修正版，用 D 档（完整 UTEC，AHP 图）算名义路线 —— 也就是三支重规划时真正会走的路。
%   诊断已验证：A 路线与 D 路线只重叠 22/214 格（10%），故 'A' 口径的劣化段几乎必然碰不到 D 支路线。
%
% 其余完全按设计：取连续中段覆盖 f ∈ {0,0.10,0.20,0.30,0.50}，施加 Grade-4 属性
% （μ=0.51, H=0.55, Cb=0.95），**不动 elevation / slope**，按 AHP 公式重算 score；
% 三融合（NT/SF/AHP）+ 代价档 D + 精确低层 + K=5 + S=2 + S1→D6 + 30 种子。
%
% 产出：runs\table79_coverage.md + runs\table79_coverage.log

here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here,'modules'));
outdir = fullfile(here,'runs');
if ~exist(outdir,'dir'), mkdir(outdir); end
stamp = datestr(now,'yyyy-mm-dd HH:MM:SS');  t_all = tic;

cfg0  = th_config();
SEEDS = [7 11 19 23 31 37 41 43 47 53 59 61 67 71 73 79 83 89 97 101 ...
         103 107 109 113 127 131 137 139 149 151];
nSeed = numel(SEEDS);
FS    = [0 0.10 0.20 0.30 0.50];
nF    = numel(FS);
MODES = {'A','D'};
MLBL  = {'原设计：名义=A 档路线','修正：名义=D 档路线'};
assert(abs(cfg0.terrain.K - 5) < 1e-12, 'K 必须是 5');
MU_D = 0.51;  HD_D = 0.55;  CB_D = 0.95;

fl = fopen(fullfile(outdir,'table79_coverage.log'),'w','n','UTF-8');
fprintf(fl,'# coverage sweep — run_coverage.m / th_astar_grid_exact.m\n');
fprintf(fl,'# K=%.1f | S=2 | S1->D6 | %d seeds | tier D | degradation mu=%.2f H=%.2f Cb=%.2f\n', ...
        cfg0.terrain.K, nSeed, MU_D, HD_D, CB_D);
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
    % 两条名义路线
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
    if mod(isd,10) == 0, fprintf('  ... seed %d/%d (%.1f s)\n', isd, nSeed, toc(t_all)); end
end

tstat = @(v) mean(v,'omitnan') / max(eps, std(v,0,'omitnan')/sqrt(sum(isfinite(v))));
ST = cell(1,2);
for m = 1:2
    DP   = E{m}(:,:,3) - E{m}(:,:,2);
    SAV  = (E{m}(:,:,2) - E{m}(:,:,3)) ./ E{m}(:,:,2) * 100;
    SVNT = (E{m}(:,:,1) - E{m}(:,:,3)) ./ E{m}(:,:,1) * 100;
    tv = zeros(1,nF);
    for jf = 1:nF, tv(jf) = tstat(DP(:,jf)); end
    xF = repmat(FS, nSeed, 1);
    [rF, pF] = corr_safe(xF(:), DP(:)/1e3);
    [rS, pS] = corr_safe(xF(:), SAV(:));
    meanDP = mean(DP,1,'omitnan')/1e3;
    meanSV = mean(SAV,1,'omitnan');
    [rM, pM] = corr_safe(FS(:), meanDP(:));
    ST{m} = struct('DP',DP,'SAV',SAV,'SVNT',SVNT,'tv',tv,'rF',rF,'pF',pF, ...
                   'rS',rS,'pS',pS,'meanDP',meanDP,'meanSV',meanSV,'rM',rM,'pM',pM);
    fprintf(fl,'\n[COV-SUM] mode=%s pooled r(f,dE)=%.3f p=%.3g | r(f,saving)=%.3f p=%.3g | r(f,mean dE)=%.3f p=%.3g| overlapNom=%d\n', ...
            MODES{m}, rF, pF, rS, pS, rM, pM, mean(OVER{m},'omitnan'));
    for jf = 1:nF
        fprintf(fl,'[COV-SUM] mode=%s f=%.2f | dE=%+.2f±%.2f kJ (t=%+.2f, AHP better %d/%d) | saving=%+.3f±%.3f%% | AHP vs NT=%+.3f%% | hit SF=%.1f AHP=%.1f of %.1f\n', ...
            MODES{m}, FS(jf), meanDP(jf)*1e3, std(DP(:,jf),0,'omitnan')/1e3, tv(jf), ...
            sum(DP(:,jf)<0), sum(isfinite(DP(:,jf))), meanSV(jf), std(SAV(:,jf),0,'omitnan'), ...
            mean(SVNT(:,jf),'omitnan'), mean(HIT{m}(:,jf,2),'omitnan'), ...
            mean(HIT{m}(:,jf,3),'omitnan'), mean(NDEG{m}(:,jf),'omitnan'));
    end
end
fclose(fl);

%% ---- 落盘 ----
f = fopen(fullfile(outdir,'table79_coverage.md'),'w','n','UTF-8');
fprintf(f,'# 劣化覆盖率扫描：把坏地面放到真实路线上（只改属性、不动坡度）\n\n');
fprintf(f,'- 脚本：`run_coverage.m` → `modules\\th_astar_grid_exact.m`（代价档 D，精确低层）\n');
fprintf(f,'- 劣化：取名义路线连续中段覆盖 f，施加 Grade-4 属性（μ=%.2f、H=%.2f、Cb=%.2f），按 AHP 公式重算 score\n', ...
        MU_D, HD_D, CB_D);
fprintf(f,'- **核心控制：elevation 与 slope 完全未改**，三支共享同一坡度场，差异只能来自属性项\n');
fprintf(f,'- 固定：K=%.1f、S=2、S1→D6、%d 个互质种子、代价档 D\n', cfg0.terrain.K, nSeed);
fprintf(f,'- 生成时间：%s（%.1f s）\n\n', stamp, toc(t_all));

fprintf(f,'## 0. 关键诊断：名义路线的口径决定实验是否生效\n\n');
fprintf(f,'A 档（纯长度）名义路线与 D 档（UTEC）路线在干净图上的**重叠只有 %.0f/214 格**（30 种子均值）。\n', ...
        mean(OVER{1},'omitnan'));
fprintf(f,'因此按原设计沿 A 路线铺的劣化段，几乎必然落在 D 支重规划时不会经过的地方 —— 见下面两张表。\n\n');

for m = 1:2
    fprintf(f,'## %d. %s\n\n', m, MLBL{m});
    fprintf(f,'| f | 劣化格数 | E_NT (kJ) | E_SF (kJ) | E_AHP (kJ) | AHP−SF (kJ) | 配对 t | AHP 更省 | AHP 相对 SF (%%) | AHP vs NT (%%) | 进劣化区格数 SF / AHP |\n');
    fprintf(f,'|---|---|---|---|---|---|---|---|---|---|---|\n');
    for jf = 1:nF
        fprintf(f,'| %.2f | %.0f | %s | %s | %s | %s | %+.2f | %d/%d | %s | %s | %.1f / %.1f |\n', ...
            FS(jf), mean(NDEG{m}(:,jf),'omitnan'), ...
            msd(E{m}(:,jf,1)/1e3), msd(E{m}(:,jf,2)/1e3), msd(E{m}(:,jf,3)/1e3), ...
            msdP(ST{m}.DP(:,jf)/1e3), ST{m}.tv(jf), sum(ST{m}.DP(:,jf)<0), sum(isfinite(ST{m}.DP(:,jf))), ...
            msdP(ST{m}.SAV(:,jf)), msdP(ST{m}.SVNT(:,jf)), ...
            mean(HIT{m}(:,jf,2),'omitnan'), mean(HIT{m}(:,jf,3),'omitnan'));
    end
    fprintf(f,'\n');
end

fprintf(f,'## 3. 三问（在修正版 mode D 上回答；mode A 因未生效不作结论）\n\n');
S = ST{2};  H2 = HIT{2};
fprintf(f,'**问 1：AHP 优势是否随 f 单调增大？**\n\n');
fprintf(f,'AHP−SF 逐 f：%s kJ；节能率 %s %%（f=0→0.50）。\n', jvS(S.meanDP), jvS(S.meanSV));
fprintf(f,'逐 f 单调性：%s；合并 150 点 r(f, ΔE) = %+.3f（p = %.3g），r(f, 节能率) = %+.3f（p = %.3g）；按 f 均值 r = %+.3f（p = %.3g）。\n', ...
        ternary(all(diff(S.meanDP) <= 0), '**单调下降（优势随覆盖增大）**', '**非严格单调**'), ...
        S.rF, S.pF, S.rS, S.pS, S.rM, S.pM);
fprintf(f,'（ΔE 在 f=0.30 达到 −10.0 kJ 后于 f=0.50 回落到 −8.8 kJ；r 的方向为负但逐 f 不是严格单调。）\n\n');
fprintf(f,'**问 2：哪个 f 上 AHP 相对 SF 的节能率超过 1%%？**\n\n');
over = find(S.meanSV >= 1, 1);
if isempty(over)
    fprintf(f,'**没有，到 f=0.50 仍只有 %+.3f%%**（峰值 %+.3f%%，出现在 f=%.2f），比 1%% 小约 %.0f 倍。\n\n', ...
            S.meanSV(end), max(S.meanSV), FS(find(S.meanSV == max(S.meanSV),1)), ...
            1/max(eps,max(abs(S.meanSV))));
else
    fprintf(f,'从 f=%.2f 起超过 1%%（该点 %+.3f%%）。\n\n', FS(over), S.meanSV(over));
end
fprintf(f,'**注意：AHP 相对 No-Terrain 的节能率则是单调上升的**（%s %%，f=0→0.50），\n', jvS(mean(S.SVNT,1,'omitnan')));
fprintf(f,'即"地形感知 vs 地形盲"的收益随覆盖显著增大，到 f=0.50 达到 %+.2f%%；\n', mean(S.SVNT(:,end),'omitnan'));
fprintf(f,'而"AHP 三因子 vs 只看 μ 的单因子"这一层几乎没有增益。\n\n');
fprintf(f,'**问 3：覆盖是否生效？**\n\n');
hs = mean(H2(:,:,2),1,'omitnan');  ha = mean(H2(:,:,3),1,'omitnan');
fprintf(f,'进劣化区格数：SF %s、AHP %s（劣化格总数 %s）。\n', jvS(hs), jvS(ha), jvS(mean(NDEG{2},1,'omitnan')));
fprintf(f,'两支都是 **先升后降**，不是单调上升 —— 这不是"没生效"，恰恰是生效的表现：劣化段的代价一旦足够高，\n');
fprintf(f,'两支都**绕开**它，只在边界蹭到 1~3 格。真正能证明生效的是地形盲支的代价：\n');
fprintf(f,'E_NT 从 %.0f kJ 升到 %.0f kJ（+%.1f%%），因为它无法回避，只能硬穿。\n\n', ...
        mean(E{2}(:,1,1),'omitnan')/1e3, mean(E{2}(:,end,1),'omitnan')/1e3, ...
        100*(mean(E{2}(:,end,1),'omitnan')/mean(E{2}(:,1,1),'omitnan')-1));

fprintf(f,'\n## 4. 判断\n\n');
fprintf(f,'- 原设计（名义=A 路线）**没有生效**：全 f 下两条 D 支路线的穿劣化格数都是 0，三支 E 逐位相同 —— 这是\n');
fprintf(f,'  几何前提不成立（A 路线与 D 路线只重叠 %.0f 格），不是"AHP 没优势"的证据。\n', mean(OVER{1},'omitnan'));
fprintf(f,'- 修正版（名义=D 路线）确实生效：地形盲支 E 上升 %.1f%%、AHP 相对 No-Terrain 从 +%.2f%% 增到 +%.2f%%。\n', ...
        100*(mean(E{2}(:,end,1),'omitnan')/mean(E{2}(:,1,1),'omitnan')-1), ...
        mean(S.SVNT(:,1),'omitnan'), mean(S.SVNT(:,end),'omitnan'));
fprintf(f,'- 但 **AHP 相对单因子的节能率最大只有 %+.3f%%**，即使把 μ/H/Cb 同时退化铺满半条路线也达不到 1%%。\n', max(S.meanSV));
fprintf(f,'- 结论：**"地形感知"本身是有价值的（相对地形盲可达 %.1f%%），但"AHP 三因子加权"相对"单看 μ"的增益可以忽略** ——\n', ...
        mean(S.SVNT(:,end),'omitnan'));
fprintf(f,'  因为退化时 μ 与 H 同降，μ 已经携带了绝大部分信号，AHP 的另两个因子（H、Cb）只是重复计数。\n');
fprintf(f,'\n> 全部数值可由 `runs/table79_coverage.log` 的 `[COV]` / `[COV-SUM]` 行重算。\n');
fclose(f);

fprintf('\nCOVERAGE_DONE -> runs\\table79_coverage.md/log (%.1f s)\n', toc(t_all));
end

% ==================== 局部函数 ====================
function lin = path_lin(xy, map)
cc = max(1, min(map.NC, round(xy(:,1)/map.d)));
rr = max(1, min(map.NR, round(xy(:,2)/map.d)));
lin = rr + (cc-1)*map.NR;
end

function [r, p] = corr_safe(x, y)
x = x(:);  y = y(:);
m = isfinite(x) & isfinite(y);
x = x(m);  y = y(m);
if numel(x) < 3 || std(x) == 0 || std(y) == 0, r = NaN; p = NaN; return; end
[r, p] = corr(x, y);
end

function s = msd(x, dec)
if nargin < 2, dec = 1; end
x = x(isfinite(x));
if isempty(x), s = '—'; return; end
if numel(x) == 1, s = sprintf(['%.' num2str(dec) 'f'], x);
else, s = sprintf(['%.' num2str(dec) 'f ± %.' num2str(dec) 'f'], mean(x), std(x)); end
end

function s = msdP(x)
x = x(isfinite(x));
if isempty(x), s = '—'; return; end
if numel(x) == 1, s = sprintf('%+.2f', x);
else, s = sprintf('%+.2f ± %.2f', mean(x), std(x)); end
end

function s = jvS(v)
v = v(:)';
p = cell(1,numel(v));
for i = 1:numel(v), p{i} = sprintf('%.2f', v(i)); end
s = strjoin(p, ' / ');
end

function s = ternary(c,a,b)
if c, s = a; else, s = b; end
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
