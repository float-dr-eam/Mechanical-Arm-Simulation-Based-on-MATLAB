% demo_line_distance.m
% 计算并绘制两条线段的最小距离（3D 演示）
% 线段 A: (1,1,1) -> (2,2,2)
% 线段 B: (0,0,0) -> (1,0,0)

clear; clf; hold on; axis equal; grid on;
view(3);

% 线段端点
a0 = [-1 2 0];
a1 = [1 0 4];
b0 = [2 1 0];
b1 = [3 1 5];

% 计算最小距离及最近点
[d, pA, pB, t, s] = line_min_distance(a0, a1, b0, b1);

% 绘制线段
plot3([a0(1) a1(1)], [a0(2) a1(2)], [a0(3) a1(3)], '-r', 'LineWidth', 2);
plot3([b0(1) b1(1)], [b0(2) b1(2)], [b0(3) b1(3)], '-b', 'LineWidth', 2);

% 绘制端点
plot3(a0(1), a0(2), a0(3), 'ro', 'MarkerFaceColor','r', 'MarkerSize',8);
text(a0(1), a0(2), a0(3)+0.2,"A", 'FontSize', 11, 'BackgroundColor','w');
plot3(a1(1), a1(2), a1(3), 'ro', 'MarkerFaceColor','r', 'MarkerSize',8);
plot3(b0(1), b0(2), b0(3), 'bo', 'MarkerFaceColor','b', 'MarkerSize',8);
text(b0(1), b0(2), b0(3)+0.2,"B", 'FontSize', 11, 'BackgroundColor','w');
plot3(b1(1), b1(2), b1(3), 'bo', 'MarkerFaceColor','b', 'MarkerSize',8);


% 绘制最近点与连接线
plot3([pA(1) pB(1)], [pA(2) pB(2)], [pA(3) pB(3)], '-k', 'LineWidth', 1.5);
plot3(pA(1), pA(2), pA(3), 'ks', 'MarkerFaceColor','k', 'MarkerSize',8);
plot3(pB(1), pB(2), pB(3), 'ks', 'MarkerFaceColor','k', 'MarkerSize',8);

% 注释距离与参数
txt = sprintf('D=%.3f\nAt=%.2f,Bs=%.2f', d, t, s);
mid = (pA + pB)/2;
text(mid(1), mid(2), mid(3), txt, 'FontSize', 11, 'BackgroundColor','w');

xlabel('X'); ylabel('Y'); zlabel('Z');
title('两线段最小距离图');

% 设置视角
view(45, 25);

% ----- 局部函数 -----
function [dist, pA, pB, t_out, s_out] = line_min_distance(a0, a1, b0, b1)
% 返回最短距离 dist，线段 A 上的最近点 pA，线段 B 上的最近点 pB，
% 及参数 t（A 上，pA = a0 + t*(a1-a0)）和 s（B 上）
    % 强制列向量
    % a0 = a0(:); a1 = a1(:); b0 = b0(:); b1 = b1(:);

    u = a1 - a0;          % A 方向
    v = b1 - b0;          % B 方向
    w0 = a0 - b0;

    a = dot(u,u);
    b = dot(u,v);
    c = dot(v,v);
    d = dot(u,w0);
    e = dot(v,w0);

    SMALL = 1e-12;

    % 处理退化
    if a <= SMALL && c <= SMALL
        % 两条都退化为点
        pA = a0; pB = b0;
        dist = norm(pA - pB);
        t_out = 0; s_out = 0;
        return;
    end
    if a <= SMALL
        % A 退化为点：点到线段 B
        s = dot(v, (a0 - b0)) / c;
        s = max(0, min(1, s));
        pA = a0;
        pB = b0 + s * v;
        dist = norm(pA - pB);
        t_out = 0; s_out = s;
        return;
    end
    if c <= SMALL
        % B 退化为点：点到线段 A
        t = dot(u, (b0 - a0)) / a;
        t = max(0, min(1, t));
        pB = b0;
        pA = a0 + t * u;
        dist = norm(pA - pB);
        t_out = t; s_out = 0;
        return;
    end

    % 无约束解
    denom = a*c - b*b;
    if abs(denom) > SMALL
        t = (b*e - c*d) / denom;
        s = (a*e - b*d) / denom;
    else
        % 接近平行，给初值（最终会通过端点投影比较得到正确结果）
        t = 0;
        s = (b*t - e) / c;
    end

    % 如果都在区间内，直接取
    if t >= 0 && t <= 1 && s >= 0 && s <= 1 && abs(denom) > SMALL
        pA = a0 + t * u;
        pB = b0 + s * v;
        dist = norm(pA - pB);
        t_out = t; s_out = s;
        return;
    end

    % 否则比较端点到对方线段的四种情况，选最小
    % A0 -> B
    s1 = dot(v, (a0 - b0)) / c; s1 = max(0, min(1, s1));
    pA1 = a0; pB1 = b0 + s1 * v; d1 = norm(pA1 - pB1);

    % A1 -> B
    s2 = dot(v, (a1 - b0)) / c; s2 = max(0, min(1, s2));
    pA2 = a1; pB2 = b0 + s2 * v; d2 = norm(pA2 - pB2);

    % B0 -> A
    t3 = dot(u, (b0 - a0)) / a; t3 = max(0, min(1, t3));
    pB3 = b0; pA3 = a0 + t3 * u; d3 = norm(pA3 - pB3);

    % B1 -> A
    t4 = dot(u, (b1 - a0)) / a; t4 = max(0, min(1, t4));
    pB4 = b1; pA4 = a0 + t4 * u; d4 = norm(pA4 - pB4);

    [dist, idx] = min([d1 d2 d3 d4]);
    switch idx
        case 1
            pA = pA1; pB = pB1; t_out = 0; s_out = s1;
        case 2
            pA = pA2; pB = pB2; t_out = 1; s_out = s2;
        case 3
            pA = pA3; pB = pB3; t_out = t3; s_out = 0;
        case 4
            pA = pA4; pB = pB4; t_out = t4; s_out = 1;
    end
end