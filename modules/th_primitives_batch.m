function B = th_primitives_batch(cfg, prims)
% TH_PRIMITIVES_BATCH 把 8 航向 × n 条基元的轨迹拼成长数组，供批量代价计算
%   B.traj 拼装后的轨迹点（已按 th_cost 的规则抽稀：Kdec=5，末点保留）
%   B.gid  每点所属基元编号（1..n）
%   B.first 每条基元首点标记（分段差分用）
%   B.a_lat 每点横向加速度 |v*omega|（仅弧段非零）
%   B.scl  每条基元的弧长缩放系数（抽稀后弧长 -> 原始弧长）
%   B.v/B.T/B.kind 每条基元的速度、时长、类别
na = numel(prims); n1 = numel(prims{1});
nTot = na * n1;
ns = zeros(nTot, 1); sc = ones(nTot, 1); vv = zeros(nTot, 1);
Tt = zeros(nTot, 1); kid = zeros(nTot, 1);
% ---- 第一遍：按 th_cost 的规则抽稀并统计点数 ----
k = 0;
for h = 1:na
    for i = 1:n1
        pr = prims{h}(i); k = k + 1;
        n0 = size(pr.traj, 1);
        if n0 > 12
            idx = unique([1:5:n0, n0])';
        else
            idx = (1:n0)';
        end
        ns(k) = numel(idx);
        t0 = pr.traj(:, 1:2); t = t0(idx, :);
        Lraw = sum(sqrt(sum(diff(t0).^2, 2)));
        Ldec = sum(sqrt(sum(diff(t).^2, 2)));
        if Ldec > 0, sc(k) = Lraw / Ldec; end
        vv(k) = pr.v; Tt(k) = pr.T;
        if isfield(pr, 'kind') && strcmp(pr.kind, 'straight')
            kid(k) = 1;
        elseif isfield(pr, 'kind') && strcmp(pr.kind, 'arc')
            kid(k) = 2 + (pr.R > 8);
        else
            kid(k) = 4;
        end
    end
end
Ntot = sum(ns);
% ---- 第二遍：填充 ----
traj = zeros(Ntot, 2); gid = zeros(Ntot, 1); alat = zeros(Ntot, 1);
p = 0; k = 0;
for h = 1:na
    for i = 1:n1
        pr = prims{h}(i); k = k + 1;
        n0 = size(pr.traj, 1);
        if n0 > 12
            idx = unique([1:5:n0, n0])';
        else
            idx = (1:n0)';
        end
        t = pr.traj(idx, 1:2);
        n = numel(idx);
        traj(p+1:p+n, :) = t;
        gid(p+1:p+n) = k;
        if n > 1 && pr.tl < pr.T
            isarc = ((idx-1) * (pr.T/(n0-1))) > pr.tl;
        else
            isarc = false(n, 1);
        end
        alat(p+1:p+n) = abs(pr.v * pr.omega) * double(isarc);
        p = p + n;
    end
end
first = [true; gid(2:end) ~= gid(1:end-1)];
B = struct('traj', traj, 'gid', gid, 'first', first, 'a_lat', alat, 'scl', sc, ...
           'v', vv, 'T', Tt, 'kind', kid, 'n', nTot, 'na', na, 'n1', n1, 'Ntot', Ntot);
end