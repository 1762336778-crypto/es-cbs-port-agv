function v = accelProfile(vRef, ds, aMax)
% accelProfile 对参考速度做加减速度约束（前后向扫描，梯形速度剖面）
% 输入：vRef 原始参考速度；ds 弧长步长；aMax 最大加/减速度
v = vRef(:)';
% 前向：加速受限（速度平方约束）
for i = 2:numel(v)
    v(i) = min(v(i), sqrt(max(v(i-1)^2 + 2*aMax*ds, 0)));
end
% 后向：制动受限
for i = numel(v)-1:-1:1
    v(i) = min(v(i), sqrt(max(v(i+1)^2 + 2*aMax*ds, 0)));
end
end
