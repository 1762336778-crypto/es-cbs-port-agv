function run_tari_Q_sens(jobIdx, nJobs)
% RUN_TARI_Q_SENS  TARI 阈值 Q 的敏感性（答 Reviewer 3 第 2 条：阈值敏感性）
%
%   基座：th_astar（运动基元库，含弧段 ⇒ 有离心加速度，TARI 唯一会激活的低层）
%   场景：等级 4 斑块（μ 0.40–0.62 / H 0.44–0.66 / 斑块坡度 8–12°、6 个斑块），
%         满载 S=2，站点对 S1→D6，地图种子取 30 个互质数（Σ=30 张不同地形）。
%   臂：
%     'off'  ：安全约束关闭（opt.safety=false，w_tari 仍为 cfg 缺省 4，与
%              runs/tari_sensitivity.md 的「关」臂同口径）= 无约束基准
%     'Q060'…'Q100'：安全约束开启，cfg.safety.Q ∈ {0.60,0.70,0.80,0.90,1.00}
%
%   ★ Q 只在脚本内临时覆盖（cfgL.safety.Q），不写进 th_config.m；th_astar.m 未改。
%
% 用法（最多 3 路并行；stride 分片 + 断点续跑；单次求解 50–135 s）：
%   matlab -batch "cd('<repo>'); run_tari_Q_sens(1,3)"
%
% 产出
%   runs\_tari_Q\part_<k>.txt   逐行 TSV（RUN ... 一行一解），供 run_tari_Q_report.m 汇总
%   runs\tari_Q_w<k>.log        人读日志

if nargin < 1 || isempty(jobIdx), jobIdx = 1; end
if nargin < 2 || isempty(nJobs),  nJobs  = 1; end

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');
od = fullfile(rd, '_tari_Q');
if ~exist(rd, 'dir'), mkdir(rd); end
if ~exist(od, 'dir'), mkdir(od); end

SEEDS = seeds50();   % 统一固定种子集（前30个与旧30种子集逐位相同）
ARMS  = {'off',  0.60; ...
         'Q060', 0.60; ...
         'Q070', 0.70; ...
         'Q080', 0.80; ...
         'Q090', 0.90; ...
         'Q100', 1.00};        % 6 臂 × 30 种子 = 180 次求解
WH    = 1.5;          % cfg.task.w_h = 1.5（与 §3.8(a) 敏感性同口径）
MEXP  = 200000;
S0    = 2;

cfg0 = th_config();
cfg0.patch.n         = 6;
cfg0.patch.mu        = [0.40 0.62];
cfg0.patch.hard      = [0.44 0.66];
cfg0.patch.slope_deg = [8 12];
Q_NOM = cfg0.safety.Q;              % 标称 0.80，用于给 off 臂报"超阈点数"

done = read_done(od);
mine = find(mod((1:numel(SEEDS)) - 1, nJobs) == (jobIdx - 1));

pf = fullfile(od, sprintf('part_%02d.txt', jobIdx));
flog = fullfile(rd, sprintf('tari_Q_w%d.log', jobIdx));
fa = fopen(pf, 'a', 'n', 'UTF-8');
if fa < 0, error('cannot open %s', pf); end
fprintf(fa, '# part %d/%d | matlab=%s | started %s\n', jobIdx, nJobs, version, ...
        datestr(now, 'yyyy-mm-dd HH:MM:SS'));
fclose(fa);
wlog(flog, '=== tari_Q worker %d/%d | %d seeds × %d arms | started ===\n', ...
     jobIdx, nJobs, numel(mine), numel(ARMS));

for s = mine
    sd = SEEDS(s);
    map = th_port_map(cfg0, sd);
    [sc, gc] = pick_stations(map);
    for ia = 1:size(ARMS, 1)
        arm = ARMS{ia, 1};  Q = ARMS{ia, 2};
        key = sprintf('%d|%s', sd, arm);
        if any(strcmp(done, key))
            continue;
        end
        cfgL = cfg0;
        if strcmp(arm, 'off')
            safety = false;
        else
            safety = true;
            cfgL.safety.Q = Q;      % ★ 运行时覆盖，仅本臂生效
        end
        o = struct('safety', safety, 'max_expand', MEXP, 'w_h', WH, 'verbose', false);
        t0 = tic;
        r = th_astar(cfgL, map, sc, gc, S0, o);
        tc = toc(t0);

        ok = isfield(r,'success') && r.success;
        if ok
            aud  = th_path_audit(cfgL, map, r.xy, S0, gf(r,'vtrace',[]), gf(r,'atrace',[]));
            L    = sum(sqrt(sum(diff(r.xy).^2, 2)));
            eta  = r.eta_max;
            etaa = aud.eta_max;
            nv   = aud.n_tari_viol;              % 超阈点数（本臂 Q；off 臂用标称 0.80）
            T    = r.T_total;
            E    = r.E_phys;
            deg  = r.degraded;
            exp_ = r.expanded;
            % 另记标称 0.80 口径的超阈点数，供三臂横向对照
            cfg80 = cfgL; cfg80.safety.Q = Q_NOM;
            aud80 = th_path_audit(cfg80, map, r.xy, S0, gf(r,'vtrace',[]), gf(r,'atrace',[]));
            nv80 = aud80.n_tari_viol;
            mgn  = aud.attach_margin_min;
        else
            L = NaN; eta = NaN; etaa = NaN; nv = NaN; nv80 = NaN;
            T = NaN; E = NaN; deg = NaN; exp_ = 0; mgn = NaN;
        end

        fa = fopen(pf, 'a', 'n', 'UTF-8');
        fprintf(fa, 'RUN\t%d\t%s\t%d\t%.10g\t%.10g\t%.10g\t%.10g\t%.10g\t%.10g\t%d\t%d\t%.6f\t%.10g\t%d\n', ...
            sd, arm, ok, eta, etaa, T, E, L, tc, deg, exp_, mgn, nv, nv80);
        fclose(fa);
        wlog(flog, 'seed=%-4d arm=%-4s ok=%d eta=%.4f etaAud=%.4f T=%7.1f E=%9.3f MJ L=%7.1f m deg=%6d exp=%6d nv(Q)=%s nv(0.80)=%s t=%6.1f s\n', ...
            sd, arm, ok, eta, etaa, T, E/1e6, L, deg, exp_, num2str(nv), num2str(nv80), tc);
        done{end+1} = key; %#ok<AGROW>
    end
end
fprintf('part %d done\n', jobIdx);
end

% ==================== 工具 ====================
function done = read_done(od)
done = {};
fs = dir(fullfile(od, 'part_*.txt'));
for i = 1:numel(fs)
    txt = fileread(fullfile(od, fs(i).name));
    lines = regexp(txt, '\r?\n', 'split');
    for j = 1:numel(lines)
        L = lines{j};
        if numel(L) > 4 && strncmp(L, 'RUN', 3)
            p = strsplit(L, sprintf('\t'));
            if numel(p) >= 3
                done{end+1} = sprintf('%s|%s', p{2}, p{3}); %#ok<AGROW>
            end
        end
    end
end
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

function v = gf(s, f, d)
if isfield(s, f) && ~isempty(s.(f)), v = s.(f); else, v = d; end
end

function wlog(flog, varargin)
fid = fopen(flog, 'a', 'n', 'UTF-8');
if fid > 0
    fprintf(fid, varargin{:});
    fclose(fid);
end
end
