function export_plot_data()
% 把图 12 / 14 / 15 需要的数组导出成纯文本，供不依赖 scipy 的 Python 绘图脚本读取
here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
addpath(here); addpath(fullfile(here,'modules'));
od = fullfile(here, 'runs');

% ---------- 图 12 ----------
S = load(fullfile(od, 'fig12_paths_prim.mat'));
fid = fopen(fullfile(od, 'pd_fig12.txt'), 'w');
fprintf(fid, 'NR %d\nNC %d\nd %.10g\n', size(S.obst,1), size(S.obst,2), S.d);
fprintf(fid, 'stS %.10g %.10g\nstG %.10g %.10g\n', S.stS(1), S.stS(2), S.stG(1), S.stG(2));
wmat(fid, 'obst', S.obst);  wmat(fid, 'score', S.sc_map);
for k = 1:numel(S.XY)
    v = S.XY{k};
    if isempty(v), v = zeros(0,2); end
    wmat(fid, sprintf('path%d', k), v);
end
fprintf(fid, 'EE %.10g %.10g %.10g %.10g\n', S.EE);
fprintf(fid, 'LL %.10g %.10g %.10g %.10g\n', S.LL);
fclose(fid);

% ---------- 图 14 / 15 ----------
D = load(fullfile(od, 'fig14_15_data.mat'));
fid = fopen(fullfile(od, 'pd_fig1415.txt'), 'w');
fprintf(fid, 'NR %d\nNC %d\nd %.10g\n', size(D.obst,1), size(D.obst,2), D.d);
fprintf(fid, 'stS %.10g %.10g\nstG %.10g %.10g\n', D.stS(1), D.stS(2), D.stG(1), D.stG(2));
fprintf(fid, 'Q %.10g\nLEV %d\n', D.Q, D.LEV);
wmat(fid, 'obst', D.obst);  wmat(fid, 'score', D.sc_map);
wmat(fid, 'band', D.bandMask);
for k = 1:numel(D.XY)
    v = D.XY{k};
    if isempty(v), v = zeros(0,2); end
    wmat(fid, sprintf('path%d', k), v);
    wvec(fid, sprintf('eta%d', k), D.ETA{k});
end
fclose(fid);

fprintf('PLOTDATA_DONE\n');
end

function wmat(fid, name, M)
fprintf(fid, 'MAT %s %d %d\n', name, size(M,1), size(M,2));
for i = 1:size(M,1)
    fprintf(fid, '%.10g ', M(i,:));
    fprintf(fid, '\n');
end
end

function wvec(fid, name, v)
fprintf(fid, 'VEC %s %d\n', name, numel(v));
for i = 1:numel(v)
    fprintf(fid, '%.10g\n', v(i));
end
end
