%% 2D RRT* 算法演示（修复版 - 严格遵循论文原理）
clear; clc; close all;

%% 1. 环境与参数设置
x_min = -4; x_max = 12;
y_min = -3; y_max = 14;
start = [1, 1];
goal  = [9, 9];
obstacle = [5, 5, 2];
step = 0.5;
max_iter = 2000;           % 降低迭代次数提高运行效率
rewire_radius = 3.0;       % 重连半径
goal_thresh = 0.5;
collision_eps = 0.05;

%% 2. 初始化 RRT* 树
tree.nodes = start;
tree.parent = 0;
tree.cost = 0;
found_goal = false;
goal_node_idx = [];

%% 3. RRT* 主循环
% % ===== 1. 启动性能分析 =====
% profile on;
% ===== 1. 启动计时 =====
tic;
fprintf('开始 RRT* 搜索...\n');
for iter = 1:max_iter
    % 3.1 随机采样
    if rand() < 0.2
        q_rand = goal;
    else
        while true
            q_rand = [x_min + rand()*(x_max-x_min), ...
                      y_min + rand()*(y_max-y_min)];
            if norm(q_rand - obstacle(1:2)) > obstacle(3) + collision_eps
                break;
            end
        end
    end

    % 3.2 找最近节点
    [~, idx_near] = min(pdist2(tree.nodes, q_rand));
    q_near = tree.nodes(idx_near, :);

    % 3.3 扩展新节点
    dir = q_rand - q_near;
    dir_norm = norm(dir);
    if dir_norm == 0
        continue;
    end
    %q_new = q_near + (dir / dir_norm) * min(step, dir_norm);
    q_new = q_near + dir / dir_norm * step;
    % 3.4 碰撞检测
    if ~check_line_collision(q_near, q_new, obstacle, collision_eps)
        continue;
    end

    % 3.5 【RRT* 核心1：选择最优父节点】
    %dists_all = sqrt(sum((tree.nodes - q_new).^2, 2));
    dists_all = pdist2(tree.nodes, q_new);
    near_indices = find(dists_all < rewire_radius);
    
    min_cost = inf;
    best_parent = idx_near;

    for k = 1:length(near_indices)
        idx = near_indices(k);
        q_cand = tree.nodes(idx, :);
        if check_line_collision(q_cand, q_new, obstacle, collision_eps)
            new_cost = tree.cost(idx) + norm(q_new - q_cand);
            if new_cost < min_cost
                min_cost = new_cost;
                best_parent = idx;
            end
        end
    end

    % 3.6 添加新节点到树
    new_node_idx = size(tree.nodes, 1) + 1;
    tree.nodes = [tree.nodes; q_new];
    tree.parent = [tree.parent; best_parent];
    tree.cost = [tree.cost; min_cost];

    % 3.7 【RRT* 核心2：路径重连 Rewire】
    for k = 1:length(near_indices)
        idx = near_indices(k);
        if idx == best_parent
            continue;
        end
        q_neigh = tree.nodes(idx, :);
        
        % 检查通过q_new到邻居是否更优
        if check_line_collision(q_new, q_neigh, obstacle, collision_eps)
            cost_through_new = min_cost + norm(q_neigh - q_new);
            if cost_through_new < tree.cost(idx)
                tree.parent(idx) = new_node_idx;
                tree.cost(idx) = cost_through_new;
            end
        end
    end

    % 3.8 检查是否到达终点
    if norm(q_new - goal) < goal_thresh
        found_goal = true;
        if isempty(goal_node_idx) || tree.cost(end) < tree.cost(goal_node_idx)
            goal_node_idx = new_node_idx;
        end
        %提前退出
        % fprintf('迭代 %d/%d, 当前节点数: %d\n', iter, max_iter, size(tree.nodes,1));
        % break;
    end
    
    % 进度显示
    if mod(iter, 1000) == 0
        fprintf('迭代 %d/%d, 当前节点数: %d\n', iter, max_iter, size(tree.nodes,1));
    end
end
% ===== 3. 停止计时并输出 =====
elapsed_time = toc; % 单位：秒
fprintf('代码总运行时间：%.4f 秒\n', elapsed_time);
fprintf('平均每次迭代时间：%.6f 秒\n', elapsed_time/iter);
% % ===== 3. 停止分析并查看报告 =====
% profile off;
% profile viewer; % 弹出可视化报告窗口
%% 4. 追溯最优路径
path = [];
if found_goal && ~isempty(goal_node_idx)
    current = goal_node_idx;
    temp_path = [];
    while current ~= 0
        temp_path = [tree.nodes(current, :); temp_path];
        current = tree.parent(current);
    end

    % 二次校验路径无碰撞
    valid = true;
    for i = 1:size(temp_path,1)-1
        if ~check_line_collision(temp_path(i,:), temp_path(i+1,:), obstacle, collision_eps)
            valid = false;
            break;
        end
    end

    if valid
        path = temp_path;
        path_length = sum(sqrt(sum(diff(path).^2, 2)));
        fprintf('找到最优路径！路径长度: %.2f, 节点数: %d\n', path_length, size(path,1));
    else
        fprintf('路径存在碰撞\n');
    end
else
    fprintf('未找到有效路径\n');
end

%% 5. 可视化
figure('Position',[100,100,900,700]); hold on; grid on;
axis equal;
xlim([x_min x_max]); ylim([y_min y_max]);

% 绘制障碍（圆形）
theta = linspace(0, 2*pi, 100);
obs_x = obstacle(1) + obstacle(3)*cos(theta);
obs_y = obstacle(2) + obstacle(3)*sin(theta);
fill(obs_x, obs_y, [0.8,0.8,0.8], 'EdgeColor','none', 'DisplayName','障碍物');

% 绘制搜索树节点
plot(tree.nodes(:,1), tree.nodes(:,2), 'b.', 'MarkerSize',2, ...
     'DisplayName','搜索节点');

% 绘制部分树边（避免过于密集）
edge_sample = max(1, floor(size(tree.nodes,1)/100));
for i = 2:edge_sample:size(tree.nodes,1)
    if tree.parent(i) > 0
        plot(tree.nodes([tree.parent(i),i],1), ...
             tree.nodes([tree.parent(i),i],2), ...
             'b-', 'LineWidth',0.3, 'HandleVisibility','off');
    end
end

% 绘制起点/终点
plot(start(1), start(2), 'go', 'MarkerSize',12, 'MarkerFaceColor','g', ...
     'LineWidth',2, 'DisplayName','起点');
plot(goal(1), goal(2), 'ro', 'MarkerSize',12, 'MarkerFaceColor','r', ...
     'LineWidth',2, 'DisplayName','终点');

% 绘制最优路径
if ~isempty(path)
    plot(path(:,1), path(:,2), 'y-', 'LineWidth',3, ...
         'DisplayName','最优路径');
    plot(path(:,1), path(:,2), 'y.', 'MarkerSize',15,'HandleVisibility','off');
end

title(sprintf('RRT* 算法演示 - 迭代%d次, 路径长度%.2f', iter, ...
      sum(sqrt(sum(diff(path).^2, 2)))));
xlabel('X坐标'); ylabel('Y坐标');
legend('Location','bestoutside');

%% 辅助函数：线段碰撞检测
function is_free = check_line_collision(p1, p2, obs, eps)
    c = obs(1:2);
    r = obs(3);
    
    % 计算点到线段的最短距离
    v = p2 - p1;
    w = c - p1;
    v_norm_sq = dot(v, v);
    
    if v_norm_sq == 0
        d = norm(w);
    else
        t = max(0, min(1, dot(w, v) / v_norm_sq));
        proj = p1 + t * v;
        d = norm(c - proj);
    end
    
    is_free = (d > r + eps);
end