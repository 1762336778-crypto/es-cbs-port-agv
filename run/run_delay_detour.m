function run_delay_detour(pattern, tag)
% RUN_DELAY_DETOUR  时间延迟与绕行量（答 Reviewer 7 第 6 条）
%
%   数据源：runs\<pattern> 里的主表成功解（默认 fp_paths_s0*.mat；不重跑多机搜索）。
%   同一脚本可跑两批解集：
%     run_delay_detour()                        → fp_paths（点距判据 d_safe=3.0 口径，181 解）
%     run_delay_detour('dir_*.mat','dir')       → dir（方向感知判据 d_cross=9.0 口径，最终主表）
%   逐车计算三项：
%     Δt_wait  等待时长 = 到达时刻 − 同路径无停顿的到达时刻
%                        = 轨迹中"零位移但时间推进"的段落时长之和
%                        （th_hold 的途中停顿在 xy 里插入了同位置重复点，故可直接测出；
%                          出发间隔是整条时间轴的平移，不产生重复点，故不计入等待）
%     ΔL       绕行量   = 本解该车路径长度 − 该车逐车独立规划（indep 口径）的路径长度
%     ΔT       时间延迟 = 本解该车到达时刻 − indep 口径的到达时刻
%
%   indep 口径的复算：与 th_cbs_st_dir 内部 low() 的网格分支逐参数一致
%     （th_astar_grid_exact，cost_mode='energy'，lam=cfg.solver.lam_E，
%       wait_step=2.0，ban_margin=2.0，t_off=t0(k)，无 ban），出发前 t0 用起点等待施加。
%     该复算与 run_indep / 约束树根节点的构造完全同式，故就是主表口径下的"逐车独立"。
%
%   产出
%     runs\delay_detour_cars.csv   每车 × 每解明细
%     runs\delay_detour.mat        明细 + 汇总
%
%   不改任何既有文件（只读 runs\fp_paths_*.mat，只写 runs\）。

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here, 'modules'));
rd = fullfile(here, 'runs');
if nargin < 1 || isempty(pattern), pattern = 'fp_paths_s0*.mat'; end
if nargin < 2 || isempty(tag),     tag     = 'fp';                end

cfg = th_config();
SEEDS = [7 11 19 23 31 37 41 43 47 53 59 61 67 71 73 79 83 89 97 101 ...
         103 107 109 113 127 131 137 139 149 151];

% ---------------- 读取并合并主表成功解 ----------------
fs = dir(fullfile(rd, pattern));
if isempty(fs), error('找不到 runs\\%s', pattern); end
PS = repmat(struct('seed',0,'level','','N',0,'mode','','success',false, ...
    'E_phys',NaN,'T_total',NaN,'makespan',NaN,'nodes',0,'n_conf',0,'n_yield',0, ...
    'time',0,'timeout',false,'nPaths',0), 1, 0);
PXY = {}; PTT = {};
seen = containers.Map('KeyType','char','ValueType','logical');
for i = 1:numel(fs)
    d = load(fullfile(rd, fs(i).name));
    if ~isfield(d,'PS'), continue; end
    for k = 1:numel(d.PS)
        s = d.PS(k);
        key = sprintf('%d|%s|%d|%s', s.seed, s.level, s.N, s.mode);
        if isKey(seen, key), continue; end
        seen(key) = true;
        PS(end+1) = s;                      %#ok<AGROW>
        PXY{end+1} = d.PXY{k};              %#ok<AGROW>
        PTT{end+1} = d.PTT{k};              %#ok<AGROW>
    end
end
fprintf('合并主表记录 %d 条；成功 %d 条\n', numel(PS), sum([PS.success]));

% ---------------- 逐解逐车计 ----------------
rows = struct('seed',{},'level',{},'N',{},'mode',{},'iCar',{},'S',{},'role',{}, ...
              't0',{},'L',{},'L_ind',{},'dL',{},'T',{},'T_ind',{},'dT',{}, ...
              'wait',{},'wait_mid',{},'wait_start',{},'dTravel',{},'nrep',{},'same_as_indep',{});
maps = containers.Map('KeyType','double','ValueType','any');
tides = containers.Map('KeyType','char','ValueType','any');

tAll = tic; nrec = 0; ncar = 0;
for k = 1:numel(PS)
    s = PS(k);
    if ~s.success || isempty(PXY{k}), continue; end
    sd = s.seed;
    if ~isKey(maps, sd)
        maps(sd) = th_port_map(cfg, sd);
    end
    map = maps(sd);
    tk = sprintf('%d|%s|%d', sd, s.level, s.N);
    if ~isKey(tides, tk)
        tides(tk) = th_tide_gen(cfg, map, s.level, s.N, struct('spreadSrc', true));
    end
    tide = tides(tk);
    t0 = tide.t0;
    xyS = PXY{k};  ttS = PTT{k};
    nrec = nrec + 1;
    for i = 1:numel(tide.fleet)
        if i > numel(xyS) || ~isstruct_helper(xyS{i}) || isempty(xyS{i})
            continue;
        end
        xy = xyS{i};  tt = ttS{i}(:);
        L    = sum(sqrt(sum(diff(xy).^2, 2)));
        Tarr = tt(end);
        travel = tt(end) - tt(1);        % 纯行驶时长（不含出发前等待）
        % 等待时长：① 途中零位移段（th_hold 插入的同位置重复点）
        seg  = sqrt(sum(diff(xy).^2, 2));
        dtv  = diff(tt);
        zero = seg < 1e-9;
        wait_mid = sum(dtv(zero));
        nrep = sum(zero);

        % indep 口径复算
        o = struct('ban', struct('cell',{},'t1',{},'t2',{}), 't_off', t0(i), ...
                   'wait_step', 2.0, 'cost_mode', 'energy', 'lam', cfg.solver.lam_E, ...
                   'max_expand', 200000, 'max_wall', 60, 't_horizon', 600, 'ban_margin', 2.0);
        ri = th_astar_grid_exact(cfg, map, tide.fleet(i).src, tide.fleet(i).goal, ...
                                 tide.fleet(i).S, o);
        if ~(isfield(ri,'success') && ri.success)
            L_ind = NaN; T_ind = NaN; travel_ind = NaN; wait_start = NaN;
        else
            if t0(i) > 0, ri = th_hold(ri, 0, t0(i)); end
            L_ind = sum(sqrt(sum(diff(ri.xy).^2, 2)));
            T_ind = ri.ttrace(end);
            travel_ind = ri.ttrace(end) - ri.ttrace(1);
            % ② 出发前等待：本解首个时刻 − indep 首个时刻（th_hold 的起点分支只平移时间轴，
            %    不产生重复点，因此零位移法测不到，必须单列）
            wait_start = tt(1) - ri.ttrace(1);
        end
        dTravel = (travel - wait_mid) - travel_ind;   % 纯行驶时长之差（已扣除途中停顿）
        role = 'out'; if i > tide.nOut, role = 'ret'; end
        same = (abs(L - L_ind) < 1e-9) && (abs(Tarr - T_ind) < 1e-9) && (wait_mid + wait_start == 0);
        rows(end+1) = struct('seed', sd, 'level', s.level, 'N', s.N, 'mode', s.mode, ...
            'iCar', i, 'S', tide.fleet(i).S, 'role', role, 't0', t0(i), ...
            'L', L, 'L_ind', L_ind, 'dL', L - L_ind, ...
            'T', Tarr, 'T_ind', T_ind, 'dT', Tarr - T_ind, ...
            'wait', wait_start + wait_mid, 'wait_mid', wait_mid, 'wait_start', wait_start, ...
            'dTravel', dTravel, 'nrep', nrep, 'same_as_indep', same); %#ok<AGROW>
        ncar = ncar + 1;
    end
    if mod(nrec, 20) == 0
        fprintf('  ... %d 解 / %d 车，用时 %.0f s\n', nrec, ncar, toc(tAll));
    end
end
fprintf('完成：%d 个成功解、%d 条车记录，用时 %.0f s\n', nrec, ncar, toc(tAll));

% ---------------- 落盘 ----------------
fid = fopen(fullfile(rd, sprintf('delay_detour_cars_%s.csv', tag)), 'w', 'n', 'UTF-8');
fprintf(fid, 'seed,level,N,mode,iCar,S,role,t0,L_sol,L_ind,dL,T_sol,T_ind,dT,wait_total_s,wait_mid_s,wait_start_s,dTravel_s,n_dup_pts,same_as_indep\n');
for k = 1:numel(rows)
    r = rows(k);
    fprintf(fid, '%d,%s,%d,%s,%d,%d,%s,%.4f,%.6f,%.6f,%+.6f,%.4f,%.4f,%+.4f,%.4f,%.4f,%.4f,%+.4f,%d,%d\n', ...
        r.seed, r.level, r.N, r.mode, r.iCar, r.S, r.role, r.t0, ...
        r.L, r.L_ind, r.dL, r.T, r.T_ind, r.dT, r.wait, r.wait_mid, r.wait_start, ...
        r.dTravel, r.nrep, r.same_as_indep);
end
fclose(fid);
save(fullfile(rd, sprintf('delay_detour_%s.mat', tag)), 'rows');
fprintf('已写 runs\\delay_detour_cars_%s.csv 与 runs\\delay_detour_%s.mat\n', tag, tag);
end

function tf = isstruct_helper(x)
tf = isnumeric(x) && size(x,2) == 2;
end
