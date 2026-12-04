function tari = computeTARI(v, kappa, thetaLat, thetaLon, hcg, trackWidth, g)
% computeTARI 计算三维地形下的地形自适应侧翻指数（对应大论文式 2-x4）
% 输入：
%   v        速度向量 (m/s)
%   kappa    路径曲率向量 (1/m)
%   thetaLat 横向坡度向量 (rad)
%   thetaLon 纵向坡度向量 (rad)
%   hcg      等效质心高度 (m)（随载荷变化）
%   trackWidth 等效轮距 T_track (m)
%   g        重力加速度 (m/s^2)
% 输出：TARI 值向量，越接近 1 越接近侧翻临界
a_lat    = v.^2 .* kappa;              % 弯道离心加速度 a_lat = v^2/R = v^2*kappa
a_static = g .* tan(thetaLat);         % 横向坡度重力分量 a_static = g*tan(theta_lat)
tari = 2 .* hcg .* (a_static + a_lat) ./ (trackWidth .* g .* cos(thetaLon));
end
