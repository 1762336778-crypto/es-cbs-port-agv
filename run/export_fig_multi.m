function export_fig_multi()
% EXPORT_FIG_MULTI  导出多车组作图数据（图 19-22 用）
% 输出 runs/fig_multi.csv: cell,method,n,ok,Emu,Esd,MKmu,Tmu,time
fid = fopen('runs/fig_multi.csv', 'w');
fprintf(fid, 'cell,method,n,ok,Emu,Esd,MKmu,Tmu,solvemu\n');

files = {'dir50_v1', 'dir50_v2', 'dir50_v3', 'dir50_fix1'};
PS = struct([]);
for k = 1:numel(files)
    f = fullfile('runs', [files{k} '.mat']);
    if ~exist(f, 'file'), continue; end
    S = load(f);
    if isfield(S, 'PS'), PS = [PS, S.PS]; end %#ok<AGROW>
end
% ECBS（A0 臂）
S = load('runs/abf_ecbs50.mat');
for j = 1:numel(S.PS)
    r = S.PS(j);
    r.mode = 'ecbs';
    if isempty(PS), PS = r; else, PS(end+1) = r; end %#ok<AGROW>
end

cells = {'low', 4; 'mid', 8; 'low', 12};
meths = {'cbs', 'icbs', 'ecbs', 'pbs', 'escbs'};
for c = 1:size(cells, 1)
    for m = 1:numel(meths)
        sel = [];
        for j = 1:numel(PS)
            r = PS(j);
            if ~strcmp(r.level, cells{c,1}), continue; end
            if r.N ~= cells{c,2}, continue; end
            if ~strcmp(r.mode, meths{m}), continue; end
            sel(end+1) = j; %#ok<AGROW>
        end
        if isempty(sel), continue; end
        ok = arrayfun(@(j) PS(j).success, sel);
        n = numel(sel); nok = sum(ok);
        E = arrayfun(@(j) PS(j).E_phys, sel(ok == 1)) / 1e3;
        MK = arrayfun(@(j) PS(j).makespan, sel(ok == 1));
        TT = arrayfun(@(j) PS(j).time, sel(ok == 1));
        if isempty(E)
            fprintf(fid, '%s%d,%s,%d,0,NaN,NaN,NaN,NaN,NaN\n', cells{c,1}, cells{c,2}, meths{m}, n);
        else
            fprintf(fid, '%s%d,%s,%d,%d,%.4f,%.4f,%.2f,%.2f,%.3f\n', ...
                cells{c,1}, cells{c,2}, meths{m}, n, nok, mean(E), std(E), mean(MK), mean(TT), mean(TT));
        end
    end
end
fclose(fid);
fprintf('done\n');
end
