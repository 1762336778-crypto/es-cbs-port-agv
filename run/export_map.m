function export_map(seedIn)
% 导出指定种子的地图数据，供 Python 画路径图
cfg = th_config();
map = th_port_map(cfg, seedIn);
obst = double(map.obstacle);
score = map.score;
score = (score - min(score(:))) / (max(score(:)) - min(score(:)) + eps);
sc = map.score;   % 原始分数（保留）
d = map.d; NR = map.NR; NC = map.NC;
save(fullfile('runs', 'map_seed.mat'), 'obst', 'score', 'sc', 'd', 'NR', 'NC', 'seedIn');
fprintf('done seed=%d  NR=%d NC=%d d=%.3f\n', seedIn, NR, NC, d);
end
