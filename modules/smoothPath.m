function [xs, ys, s] = smoothPath(px, py, nSamples)
% smoothPath 对折线路径做三次 B 样条平滑，并重采样为等弧长序列
% 输入：
%   px, py    折线路径坐标
%   nSamples  采样点数
% 输出：
%   xs, ys    平滑曲线点（等弧长采样）
%   s         累计弧长向量 (m)
order = 4;                          % 三次样条
k = order - 1;                      % 端点重复次数（夹紧端点：保证曲线通过首末点）
pxc = [repmat(px(1), 1, k), px(:)', repmat(px(end), 1, k)];
pyc = [repmat(py(1), 1, k), py(:)', repmat(py(end), 1, k)];
c = spcrv([pxc; pyc], order, nSamples);
xs0 = c(1,:); ys0 = c(2,:);
s  = cumsum([0, sqrt(diff(xs0).^2 + diff(ys0).^2)]);
% 去重：夹紧端点会在两端产生零长度段，避免 interp1 非唯一采样点报错
[s, iu] = unique(s, 'stable');
xs0 = xs0(iu); ys0 = ys0(iu);
% 等弧长重采样
sm = linspace(0, s(end), nSamples);
xs = interp1(s, xs0, sm, 'spline');
ys = interp1(s, ys0, sm, 'spline');
s  = sm;
end
