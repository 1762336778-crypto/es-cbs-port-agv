function kappa = computeCurvature(xs, ys)
% computeCurvature 用数值微分计算路径曲率 kappa(s)
% kappa = |x'y'' - y'x''| / (x'^2 + y'^2)^(3/2)
dx  = gradient(xs);  dy = gradient(ys);
ddx = gradient(dx);  ddy = gradient(dy);
den = (dx.^2 + dy.^2).^(1.5);
kappa = abs(dx .* ddy - dy .* ddx) ./ (den + 1e-9);
% 端点修正（数值微分在端点失真）
kappa(1) = kappa(2);
kappa(end) = kappa(end-1);
end
