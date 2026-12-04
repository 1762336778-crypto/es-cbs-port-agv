function [vRef, vKappa, vTARI] = speedLimit(kappa, thetaLat, thetaLon, hcg, trackWidth, omegaMax, vCruise, Q, g)
% speedLimit 双重限速模型（对应大论文式 5-x）：曲率约束 + TARI 安全约束
% 输入：
%   kappa 曲率向量；thetaLat/thetaLon 横/纵坡向量（均与路径等长）
%   hcg 质心高度；trackWidth 轮距；omegaMax 最大角速度；vCruise 巡航速度；Q TARI 阈值；g 重力
% 输出：
%   vKappa 运动学（曲率）限速：v_kappa = omega_max / kappa
%   vTARI  动力学（TARI）限速：v_TARI = sqrt(a_safe / kappa)
%   vRef   合成参考速度：min(v_cruise, v_kappa, v_TARI)
vKappa = omegaMax ./ (kappa + 1e-6);
% TARI <= Q 反解允许合成横向加速度上界 a_safe
a_safe = Q .* trackWidth .* g .* cos(thetaLon) ./ (2 .* hcg) - g .* tan(thetaLat);
a_safe = max(a_safe, 1e-3);                 % 下限保护（极端横坡按极低速度处理）
vTARI  = sqrt(a_safe ./ (kappa + 1e-6));
vRef   = min(min(vCruise, vKappa), vTARI);
vRef   = max(vRef, 0.1);                    % 最低速度下限
end
