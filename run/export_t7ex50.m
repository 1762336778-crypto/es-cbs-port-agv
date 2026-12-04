function export_t7ex50()
% 把 t7ex50.mat 的 E7/L7 导成 CSV，供 Python 画图
S = load('runs/t7ex50.mat');
E7 = S.E7; L7 = S.L7; tiers = S.tiers; seeds = S.SEEDS;
fid = fopen('runs/t7ex50_export.csv','w');
fprintf(fid,'seed,payload,tier,E_kJ,L_m\n');
for a = 1:size(E7,1)
    for b = 1:size(E7,2)          % 3 种载荷
        for c = 1:size(E7,3)      % 4 个模型
            fprintf(fid,'%d,%d,%s,%.6f,%.6f\n', seeds(a), b-1, tiers{c}, E7(a,b,c), L7(a,b,c));
        end
    end
end
fclose(fid);
fprintf('done %d rows\n', size(E7,1)*size(E7,2)*size(E7,3));
end
