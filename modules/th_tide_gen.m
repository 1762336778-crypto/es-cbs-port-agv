function tide = th_tide_gen(cfg, map, level, Noverride, opt)
% TH_TIDE_GEN  生成一档港口潮汐工况（正文 §4.5.1 港口潮汐工况设置）
%
%   "潮汐" = 任务量的周期性波动（集中到港 / 集中离港时段）。三档：
%     'low'   平峰：车队规模小、出发间隔长
%     'mid'   过渡：居中
%     'high'  峰值：车队规模大、出发间隔短
%
%   ★ 工况采用"对偶往返"结构（第 4 章对比实验的前提）
%     港口 AGV 的作业是闭环的：重载出港（岸桥→堆场）卸箱后，必须空载回港
%     （堆场→岸桥）等待下一次装货。若工况只含单向出港流，全队唯一共用路段
%     只是码头区出口（约 24 m，合 4 s 行程），而港区网格路网有 9680 个自由
%     单元，两车只要错开数秒便永久分离，"多车协同"退化为"各车独立规划"。
%
%     th_gap_scan.m ~ th_gap_scan5.m 的五轮实测（副本 results/gap_scan*.txt）
%     给出两个否定性结论：
%       ① 冲突量在施加出发间隔后断崖归零 —— 单向流下令队内不存在真实冲突；
%       ② 唯一能稳定产生冲突的结构，是让回港车的 OD 恰为某台出港车的精确
%          逆行（相向而行、共用同一条路径）。此类冲突无法靠调整出发间隔
%          消除，必须由高层协同机制消解。
%     故本函数令车队后半为前半的精确逆行（空载回港）。
%
%     三档参数由 th_gap_scan5.m 细网格标定（gap = 4:2:24），选点标准为
%     "三档冲突量单调递增、且均足以区分五种协同方法"：
%       low  gap=16 s → 8 条冲突 | mid gap=8 s → 9 条 | high gap=6 s → 17 条
%
% 输出 struct tide
%   .level  档位名（'low' | 'mid' | 'high'）
%   .N      车队规模
%   .gap    出发间隔（s）：第 i 台车的出发时刻为 (i-1)*gap
%   .t0     1×N 出发时刻（s），由 th_cbs 以"起点等待"方式施加
%   .fleet  1×N 车队结构：.src .goal .S .SOC .d_rem .d_tot
%   .nSrc   1×N 各车取货位编号（缺省口径下出港车为 1、回港车为 1；
%           §5.5 spreadSrc 下各车为各自岸桥编号 1~5）
%   .nOut   出港车数（回港车的第一台编号减 1）
%   .pairOf 1×N 回港车 ↦ 所对应出港车的编号（出港车为 0）
%   .spread 是否启用多岸桥分散出发（logical）
%   .snap   参数口径快照（供表 4-3 使用）
%
% 可选第 4 参数 Noverride（§4.5.3 规模扩展实验用）
%   给定后覆盖该档位的默认车队规模，只保留档位对应的出发间隔 gap。
%   例：th_tide_gen(cfg, map, 'mid', 8) 生成"中档间隔 + 8 台车"的工况。
%   规模扩展实验要求任务量随车队规模同步增加（说明.txt 纪律①），故每台车
%   都带独立的 OD 对（出港车轮转 6 个堆场箱区、回港车与之配成精确逆行），
%   车队的总任务量天然正比于 N。
%
% 可选第 5 参数 opt（§5.5 场景泛化实验用）
%   opt.spreadSrc = true 时，出港车按 i 轮流分配到 S1~S5（多岸桥并行作业），
%   回港车相应地返回各自岸桥。缺省（或 false）时全部出港车共用 S1，
%   与第 4 章全部对比实验的口径逐位一致。
%   例：th_tide_gen(cfg, map, 'mid', [], struct('spreadSrc', true))

    if nargin < 4, Noverride = []; end
    if nargin < 5 || isempty(opt), opt = struct(); end
    % ★ §5.5 场景泛化用：spreadSrc = true 时，出港车不再共用岸桥 S1，
    %   而是按 i 轮流分配到 S1~S5（港口实际有 5 个岸桥并行作业）。
    %   缺省 false ⇒ 与第 4 章全部实验的行为逐位一致。
    spread = isfield(opt, 'spreadSrc') && logical(opt.spreadSrc);
    nBerth = 5;                               % 岸桥数（S1~S5）

    switch lower(level)
        case 'low',  N = 4;  gap = 16;
        case 'mid',  N = 7;  gap = 8;
        case 'high', N = 10; gap = 6;
        otherwise,   error('th_tide_gen: 未知档位 %s', level);
    end
    if ~isempty(Noverride), N = round(Noverride); end   % §4.5.3：规模脱离档位默认值
    % 规模上限：本函数的车队结构（OD 对、载荷、SOC、出发时刻）全部自建，不再
    % 以 cfg.fleet.home_S 截断 —— 那张表只登记 10 台车、且仅供 th_gui.m 展示，
    % 拿它当上限会把 §4.5.3 需要的 N=12 悄悄压回 10。物理上限取 24（5 个岸桥
    % × 6 个堆场箱区的合理并发规模）。
    N = min(N, 24);

    zi = map.zone_info;  nm = {zi.name};
    getpos = @(s) [round(mean(zi(find(strcmp(nm,s),1)).rows)), ...
                   round(mean(zi(find(strcmp(nm,s),1)).cols))];

    nOut   = max(1, ceil(N/2));               % 出港车数（前一半，共用岸桥 S1）
                                              % ★ 下界取 1 而非 2：N=2 时（§4.5.3 最小规模）
                                              %   max(2,·) 会给出 0 台回港车，退化成单向流；
                                              %   N=4/7/10/12 时两种写法结果完全相同
    nShare = nOut;                            % 共用同一取货位的车辆数（= 出港车数）
    if spread, nShare = 1; end                % §5.5：多岸桥分散后不再共用
    fleet  = repmat(struct('src',[],'goal',[],'S',0,'SOC',0.9,'d_rem',300,'d_tot',300), 1, N);
    t0     = zeros(1, N);
    nSrc   = zeros(1, N);
    pairOf = zeros(1, N);

    for i = 1:N
        if i <= nOut
            % ---- 出港车：岸桥 → 各自堆场箱区，重载 ----
            %      缺省（第 4 章口径）：全部共用 S1，排队装货
            %      §5.5 spreadSrc：轮流分配到 S1~S5，多岸桥并行作业
            if spread
                sName = sprintf('S%d', 1 + mod(i-1, nBerth));
            else
                sName = 'S1';
            end
            % ★ §5.5：配对表 dmap 决定出港车去哪个堆场箱区。
            %   缺省 1:6 ⇒ 就近配对（S1→D1、S2→D2…），起终点近似共线；
            %   交叉配对则强制车辆横穿路网，路径不再近乎竖直，对协同避让的
            %   考察价值更高。回港车始终是该出港车的精确逆行（见下方 else 支）。
            if isfield(opt, 'dmap') && ~isempty(opt.dmap)
                dm = opt.dmap(:)';
            else
                dm = 1:6;
            end
            dName = sprintf('D%d', dm(1 + mod(i-1, numel(dm))));
            fleet(i).src  = getpos(sName);
            fleet(i).goal = getpos(dName);
            fleet(i).S    = mod(i-1, 3);      % 空载 / 单箱 / 双箱 轮转
            nSrc(i)       = str2double(sName(2:end));
        else
            % ---- 回港车：某台出港车的精确逆行，空载返港 ----
            j = 1 + mod(i-nOut-1, nOut);      % 所对应的出港车编号
            fleet(i).src  = fleet(j).goal;    % 从该出港车的卸货箱区出发
            fleet(i).goal = fleet(j).src;     % 空载返回同一岸桥
            fleet(i).S    = 0;
            nSrc(i)       = nSrc(j);          % 返港岸桥 = 所对应出港车的岸桥
            pairOf(i)     = j;
        end
        fleet(i).SOC   = cfg.fleet.battery(1 + mod(i-1, numel(cfg.fleet.battery)));
        fleet(i).d_rem = 300;                 % 初始进度均为 0（进度要素 = 1 - d_rem/d_tot）
        fleet(i).d_tot = 300;
        t0(i)          = (i-1) * gap;         % 串行排队出发（规则 A，见 th_gap_scan4.m）
    end

    tide = struct('level', lower(level), 'N', N, 'gap', gap, 't0', t0, ...
                  'fleet', fleet, 'nSrc', nSrc, 'nOut', nOut, 'pairOf', pairOf, ...
                  'spread', spread, ...
                  'snap', mk_snap(cfg, N, gap, nShare));
end

function s = mk_snap(cfg, N, gap, nShare)
% 参数口径快照（第 3 章定标值 + 第 4 章协同参数），供表 4-3 直接引用
    s = struct( ...
        'N', N, 'gap', gap, 'nShare', nShare, ...
        'w_h',     cfg.solver.w_h, ...
        'w_tari',  cfg.safety.w_tari, ...
        'kappa_n', cfg.agv.kappa_n, ...
        'Q',       cfg.safety.Q, ...
        'w_dpcr',  cfg.dpcr.w, ...
        'SOC_hi',  cfg.dpcr.SOC_hi, ...
        'SOC_lo',  cfg.dpcr.SOC_lo, ...
        'd_safe',  cfg.cbs.d_safe, ...
        'd_follow',cfg.cbs.d_follow, ...
        'dt',      cfg.cbs.dt, ...
        'beta0',   cfg.cbs.beta0, ...
        'a_brake', cfg.agv.a_brake, ...
        'v_max',   cfg.agv.v_max);
end
