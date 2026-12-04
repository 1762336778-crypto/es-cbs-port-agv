function smoke_test()
% SMOKE_TEST  最小自检：确认本包在被单独下载后可以运行
%
% 依次检查：
%   ① 路径与配置可加载
%   ② 地图生成可运行（同一素数种子应复现同一张图）
%   ③ 精确栅格低层可解出单条路径
%   ④ 冲突判据与后验审计可调用
%
% 用法：matlab -batch "cd('<repo>'); addpath(pwd); addpath('modules'); smoke_test"

here = fileparts(mfilename('fullpath'));
repo = fileparts(here);
addpath(repo); addpath(fullfile(repo, 'modules'));

fprintf('=== ES-CBS smoke test ===\n');
ok = true;

% ① 配置
cfg = th_config();
fprintf('[1] config loaded      : K = %.2f, cell = %.1f m, rows x cols = %d x %d\n', ...
        cfg.terrain.K, cfg.map.cell_size, cfg.map.rows, cfg.map.cols);

% ② 地图可复现
cfg.patch.n = 0;                       % 干净图
m1 = th_port_map(cfg, 7);
m2 = th_port_map(cfg, 7);
same = isequal(m1.score, m2.score) && isequal(m1.elevation, m2.elevation);
fprintf('[2] map reproducible   : seed 7 -> identical score and elevation = %d\n', same);
if ~same, ok = false; end

% ③ 精确栅格低层
[sc, gc] = local_stations(m1);
r = th_astar_grid_exact(cfg, m1, sc, gc, 2, ...
        struct('cost_terms', 'D', 'max_wall', 60, 'eval_map', m1));
fprintf('[3] exact grid solver  : success = %d, E_phys = %.1f kJ, L = %.1f m\n', ...
        r.success, r.E_phys/1e3, r.L);
if ~r.success, ok = false; end

% ④ 审计
a = th_path_audit(cfg, m1, r.xy, 2);
fprintf('[4] post-hoc audit     : peak TARI = %.4f, over-threshold pts = %d, feasible = %d\n', ...
        a.eta_max, a.n_tari_viol, a.feasible);

if ok
    fprintf('\nSMOKE TEST PASSED\n');
else
    fprintf('\nSMOKE TEST FAILED\n');
end
end

function [sc, gc] = local_stations(map)
sc = []; gc = [];
for k = 1:numel(map.station)
    if strcmp(map.station(k).name, 'S1'), sc = [map.station(k).r, map.station(k).c]; end
    if strcmp(map.station(k).name, 'D6'), gc = [map.station(k).r, map.station(k).c]; end
end
end
