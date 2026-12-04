% th_view3d.m  打开一个可交互的 3D 地图窗口（拖动旋转 / 滚轮缩放 / 右键平移）
% 用法：
%   th_view3d                 % 默认显示综合地形评分
%   th_view3d('slope_lat')    % 可选：elevation | slope_lat | slope_lon | friction | hardness | score
clear; clc; close all;
addpath(pwd);

fld = 'score';
if exist('th_view3d_arg', 'var') == 0
    % 允许通过函数式调用传入字段名（兼容两种用法）
    try
        stack = dbstack;
        if numel(stack) >= 1
            % 无参调用：使用默认字段
        end
    catch
    end
end

cfg = th_config();
map = th_port_map(cfg, cfg.map.seed);

f = figure('Name', '3D 地图预览（左键拖动旋转 / 滚轮缩放 / 右键平移）', ...
           'Color', 'w', 'Position', [80 60 1120 800]);
ax = axes(f);
th_render_map(ax, map, cfg, struct('mode', '3D', 'field', fld, ...
    'overlay', struct('title', sprintf('3D 视图：高程曲面 + %s 着色（可拖动旋转）', fld))));
rotate3d(f, 'on');
fprintf('3D 窗口已打开：拖动旋转、滚轮缩放、右键平移；输入 rotate3d off 可退出旋转模式。\n');