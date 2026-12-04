% th_ascii_view.m  把 PNG 转成 ASCII 网格，用于无视觉环境下判断图像结构
A = imread('<repo>\大论文\第一版\图片\第三章\图3-3_四带布局与单元属性.png');
[H, W, ~] = size(A);
g = mean(double(A), 3);
NB = 18;
fprintf('VIEW size=%dx%d\n', W, H);
for i = 1:NB
    row = '';
    for j = 1:NB
        r1 = floor((i-1)*H/NB)+1; r2 = floor(i*H/NB);
        c1 = floor((j-1)*W/NB)+1; c2 = floor(j*W/NB);
        blk = g(r1:r2, c1:c2);
        dk = mean(blk(:) < 80); gr = mean(blk(:) >= 80 & blk(:) < 215);
        if dk > 0.35, ch = '#';
        elseif dk > 0.06, ch = '+';
        elseif gr > 0.35, ch = 'g';
        elseif gr > 0.06, ch = '-';
        else, ch = '.';
        end
        row = [row ch];
    end
    fprintf('ROW %2d | %s\n', i, row);
end
VIEW_DONE_OK