function run_ahp_wt(shardIdx, nShard, kList, fDeg, tagName, wA)
% RUN_AHP_SENS  「让 AHP 敏感」的三维扫描：劣化类型 × 归一化系数 K × 加权策略
%
% 口径（逐条复用 run_coverage.m，不改任何既有模块）：
%   ① 干净图 cfg.patch.n = 0 → 用 D 档（完整 UTEC）算名义路线 → 取**连续中段**覆盖 f
%   ② 只在脚本层改写 map.friction / map.hardness / map.base_cost，
%      **不动 elevation / slope** ⇒ 三支共享同一坡度场
%   ③ 每格 score 按当前加权策略重算：score = w1*k1*(1-mu)+w2*k2*(1-H)+w3*Cb
%   ④ 规划器 th_astar_grid_exact（cost_terms 'D'，精确低层），S=2，S1→D6
%
% 维度
%   劣化类型  1 C   共线：劣化格同时压 μ 与 H（= 现状）
%             2 M   仅摩擦：只压 μ（模拟油污）
%             3 Hh  仅硬度：只压 H（模拟路基沉降）
%             4 D   解耦混合：劣化段**前一半只压 μ、后一半只压 H**（空间分离，同一格不叠两类）
%   K         5.0 / 1.0 / 0.5（运行时代码覆盖，不写进 th_config.m）
%   加权      NT 地形项置零 | SF 只用摩擦（原代码定义：w(1)*k1*(1-mu)，w(1)=0.40 名义）
%             EQ (1/3,1/3,1/3) | AHP (0.40,0.40,0.20)
%
% ★ 评估口径（与 run_coverage.m 一致）：
%   E_phys 一律在「AHP 名义权重计分的地图 mapAHP」上评估（run_coverage 的 eval_map = AHP score 的 map），
%   故四支同尺可比；K 取本 block 的 K（K 是模型参数，同时进规划代价与物理评估）。
%   另存一份固定 K=5 的尺（E5_*），用于排除「尺随 K 变」的混淆。
%   地形暴露量（meanC/sumC/maxC/nDegCell）用 mapAHP 的 score，K 无关。
%
% 分片：按种子分片（shard = seed 序号 mod nShard），每 (seed,type) 写 3 行（3 档 K），
%       落盘即 fclose ⇒ 断点续跑按 (seed,type,K) 去重。
%
% 用法： run_ahp_sens(0,3) / run_ahp_sens(1,3) / run_ahp_sens(2,3)

    if nargin < 1 || isempty(shardIdx), shardIdx = 0; end
    if nargin < 2 || isempty(nShard),  nShard  = 1; end

    here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
    addpath(here); addpath(fullfile(here,'modules'));
    outdir = fullfile(here,'runs');  if ~exist(outdir,'dir'), mkdir(outdir); end

    SEEDS = [7 11 19 23 31 37 41 43 47 53 59 61 67 71 73 79 83 89 97 101 ...
             103 107 109 113 127 131 137 139 149 151];
    nSeed = numel(SEEDS);
    F_DEG = fDeg;                     % 由调用方给定（扩展扫描）
    KS    = kList;
    nK    = numel(KS);
    W_NOM = [0.400 0.400 0.200];      % AHP 名义权重（也是 SF 的 w(1) 来源）
    W_EQ  = [1/3 1/3 1/3];
    TYPES = {'C','M','Hh','D'};
    nT    = numel(TYPES);
    S_PAY = 2;
    MU_D = 0.51; HD_D = 0.55; CB_D = 0.95;    % 沿用 run_coverage.m 的 Grade-4 属性值

    tag   = tagName;
    csvF  = fullfile(outdir, sprintf('ahp_sens_%s.csv', tag));
    doneF = fullfile(outdir, sprintf('ahp_sens_%s.done', tag));
    logF  = fullfile(outdir, sprintf('ahp_sens_%s.log', tag));
    COLS  = ahp_sens_cols();  nCol = numel(COLS);

    % ---------- 断点续跑 ----------
    R0 = ahp_sens_readcsv(csvF, nCol);
    doneKey = containers.Map('KeyType','char','ValueType','logical');
    for i = 1:size(R0,1)
        doneKey(key_of(R0(i,1), R0(i,2), R0(i,3))) = true;
    end

    fl = fopen(logF, 'a', 'n', 'UTF-8');
    fprintf(fl, '\n==== run_ahp_sens shard=%d/%d  %s ====\n', shardIdx, nShard, datestr(now,'yyyy-mm-dd HH:MM:SS'));
    fprintf(fl, '# f=%.2f | %d seeds | K=%s | types=%s | S=%d | S1->D6 | tier D\n', ...
            F_DEG, nSeed, mat2str(KS), strjoin(TYPES,'/'), S_PAY);
    fprintf(fl, '# resume: %d rows already on disk\n', size(R0,1));
    fclose(fl);

    cfg5 = th_config();  cfg5.terrain.K = 5.0;     % 固定尺（E5_*）
    tAll = tic;
    mySeed = find(mod((1:nSeed)-1, nShard) == shardIdx);
    nDoneRow = 0;

    for q = 1:numel(mySeed)
        isd = mySeed(q);
        sd  = SEEDS(isd);
        t0  = tic;
        try
            % ---------- ① 干净图 + 名义路线（K=5、AHP、D 档，与 run_coverage 逐位同口径）----------
            cfgC = th_config();  cfgC.patch.n = 0;
            mC   = th_port_map(cfgC, sd);
            [sc, gc] = pick_stations(mC);
            rNom = th_astar_grid_exact(cfgC, mC, sc, gc, S_PAY, ...
                     struct('cost_terms','D','max_wall',120,'eval_map',mC));
            if ~rNom.success
                logline(logF, sprintf('[SKIP] seed=%d nominal route failed', sd)); continue;
            end
            linNom = unique(path_lin(rNom.xy, mC), 'stable');
            N      = numel(linNom);
            % ---- 面状：跨越全高的竖向条带（列优先线性索引 lin = r + (c-1)*NR）----
            cc0    = floor((linNom-1)/mC.NR) + 1;
            cLo    = min(cc0);  cHi = max(cc0);
            wBand  = max(1, round(F_DEG * (cHi - cLo)));
            cStart = round((cLo + cHi - wBand)/2);
            bc     = (cStart : cStart+wBand-1);
            bc     = bc(bc >= 1 & bc <= mC.NC);
            idx    = zeros(mC.NR*numel(bc), 1);  kk = 1;
            for c2 = bc
                idx(kk:kk+mC.NR-1) = (1:mC.NR)' + (c2-1)*mC.NR;
                kk = kk + mC.NR;
            end
            nDeg   = numel(idx);
            rrIdx  = mod(idx-1, mC.NR) + 1;

            for it = 1:nT
                tp = TYPES{it};
                % ---------- ② 劣化属性（只改 μ/H/Cb）----------
                mapB = mC;
                idxA = idx;  idxB = idx([]);
                switch tp
                    case 'C'
                        mapB.friction(idx) = MU_D;  mapB.hardness(idx) = HD_D;
                    case 'M'
                        mapB.friction(idx) = MU_D;
                    case 'Hh'
                        mapB.hardness(idx) = HD_D;
                    case 'D'
                        rMid = round(mC.NR/2);
                        idxA = idx(rrIdx <= rMid);       % 上半幅：只压摩擦（油污）
                        idxB = idx(rrIdx >  rMid);       % 下半幅：只压硬度（沉降）
                        mapB.friction(idxA) = MU_D;
                        mapB.hardness(idxB) = HD_D;
                end
                mapB.base_cost(idx) = CB_D;              % 四类型一致（常数项，不和 μ/H 混淆）
                degMask = false(mC.NR*mC.NC, 1);  degMask(idx) = true;

                % ---------- ③ AHP 计分图（物理评估尺）+ 四支规划图 ----------
                mapAHP = mapB;  mapAHP.score = ahp_score(mapB, W_NOM);   % 评估尺：固定名义权重
                mPLAN  = mapB;  mPLAN.score  = ahp_score(mapB, wA);      % 规划图：可变权重
                mNT = mapB;  mNT.score = zeros(size(mapB.score));
                mSF = mapB;  mSF.score = W_NOM(1) * 3 * (1 - mapB.friction);   % ★ 原代码 SF 定义
                mEQ = mapB;  mEQ.score = ahp_score(mapB, W_EQ);
                planM = {mNT, mSF, mEQ, mPLAN};

                % ---------- ④ 逐 K 跑四支 ----------
                rows = nan(nK, nCol);
                for ik = 1:nK
                    K = KS(ik);
                    cfgK = th_config();  cfgK.terrain.K = K;
                    row = nan(1, nCol);
                    row(1) = sd;  row(2) = it;  row(3) = K;  row(4) = nDeg;  row(5) = N;
                    Ea = nan(1,4); E5 = nan(1,4); La = nan(1,4); nst = nan(1,4);
                    mCa = nan(1,4); sCa = nan(1,4); xCa = nan(1,4);
                    gNa = nan(1,4); fDa = nan(1,4);
                    for ia = 1:4
                        r = th_astar_grid_exact(cfgK, planM{ia}, sc, gc, S_PAY, ...
                              struct('cost_terms','D','max_wall',120,'eval_map',mapAHP));
                        if ~r.success, continue; end
                        Ea(ia) = r.E_phys;
                        E5(ia) = th_path_energy(cfg5, mapAHP, r.xy, S_PAY);   % 固定 K=5 尺
                        lin    = unique(path_lin(r.xy, mapAHP), 'stable');
                        v      = mapAHP.score(lin);
                        La(ia)  = r.L;   nst(ia) = numel(lin);
                        mCa(ia) = mean(v);  sCa(ia) = sum(v);  xCa(ia) = max(v);
                        gNa(ia) = sum(degMask(lin));
                        fDa(ia) = gNa(ia) / max(numel(lin),1);
                    end
                    row(6:9)   = Ea;   row(10:13) = E5;
                    row(14:17) = La;   row(18:21) = nst;
                    row(22:25) = mCa;  row(26:29) = sCa;  row(30:33) = xCa;
                    row(34:37) = gNa;  row(38:41) = fDa;
                    vMu = mapB.friction(idx);  vH = mapB.hardness(idx);
                    row(42) = mean(mC.friction(idx));  row(43) = mean(mC.hardness(idx));
                    row(44) = mean(vMu);  row(45) = std(vMu);  row(46) = min(vMu);  row(47) = max(vMu);
                    row(48) = mean(vH);   row(49) = std(vH);   row(50) = min(vH);   row(51) = max(vH);
                    row(52) = mean(vMu ~= mC.friction(idx));
                    row(53) = mean(vH  ~= mC.hardness(idx));
                    row(54) = mean(mapB.friction(idxA));
                    row(55) = mean(mapB.hardness(idxB));
                    row(56) = mean(mC.score(idx));
                    row(57) = mean(mapAHP.score(idx));
                    row(58) = max(mapAHP.score(idx));
                    rows(ik,:) = row;
                end

                % ---------- ⑤ 落盘（3 行一次写、立即 fclose）----------
                fo = fopen(csvF, 'a');
                for ik = 1:nK
                    if all(isnan(rows(ik,:))), continue; end
                    if isKey(doneKey, key_of(rows(ik,1), rows(ik,2), rows(ik,3))), continue; end
                    fprintf(fo, '%s\n', sprintf('%.10g,', rows(ik,:)));
                    doneKey(key_of(rows(ik,1), rows(ik,2), rows(ik,3))) = true;
                    nDoneRow = nDoneRow + 1;
                end
                fclose(fo);
            end
            logline(logF, sprintf('[OK]   seed=%d (%.1f s, total %.0f s)', sd, toc(t0), toc(tAll)));
        catch ME
            logline(logF, sprintf('[FAIL] seed=%d : %s | %s', sd, ME.identifier, ME.message));
        end
    end

    fid = fopen(doneF, 'w', 'n', 'UTF-8');
    fprintf(fid, 'shard=%d/%d written=%d rows elapsed=%.1f s at %s\n', ...
            shardIdx, nShard, nDoneRow, toc(tAll), datestr(now,'yyyy-mm-dd HH:MM:SS'));
    fclose(fid);
end

% ==================== 局部函数 ====================
function s = ahp_score(map, w)
    % 式(14) 的加权形式；k1 = k2 = 3（cfg.terrain.k1/k2）
    s = w(1)*3*(1 - map.friction) + w(2)*3*(1 - map.hardness) + w(3)*map.base_cost;
end

function k = key_of(sd, it, K)
    k = sprintf('%d|%d|%.4f', round(sd), round(it), K);
end

function logline(fn, s)
    f = fopen(fn, 'a', 'n', 'UTF-8');
    if f >= 0, fprintf(f, '%s  %s\n', datestr(now,'HH:MM:SS'), s); fclose(f); end
end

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
