% 2D RRTConnect算法案例（模拟七轴机器人C-Space避障）
clear; clc; close all;

% 1. 参数定义（和原始RRT一致，方便对比）
x_min = 0; x_max = 10;    % C-Space边界
y_min = 0; y_max = 10;
start = [1, 1];           % 起点（初始姿态）
goal = [9, 9];            % 终点（目标姿态）
obstacle = [5,5,2];       % 障碍（中心(5,5)，半径2）
step = 0.5;               % 扩展步长
max_iter = 1000;          % 最大迭代次数
connect_thresh = 0.5;     % 两棵树相遇的阈值（距离<1则连接）

% 2. 初始化两棵树（T_start:起点树，T_goal:终点树）
% 树结构：nodes=节点坐标，parent=父节点索引
T_start.nodes = start; T_start.parent = 0;
T_goal.nodes = goal;   T_goal.parent = 0;
found_path = false;
connect_node_start = 0;  % 相遇时起点树的节点索引
connect_node_goal = 0;   % 相遇时终点树的节点索引
% 3. RRTConnect核心循环（双向扩展）
for iter = 1:max_iter
    % ===== 第一步：扩展起点树 T_start =====
    % 随机采样
    q_rand = [x_min + rand()*(x_max-x_min), y_min + rand()*(y_max-y_min)];
    % 找近点
    [~, idx_near] = min(pdist2(T_start.nodes, q_rand));
    q_near = T_start.nodes(idx_near, :);
    % 扩展新点
    direction = q_rand - q_near;
    if norm(direction) > 0
        q_new = q_near + direction/norm(direction)*step;
    else
        continue;
    end
    
    % 检查碰撞
    if norm(q_new - obstacle(1:2)) > obstacle(3)
        T_start.nodes = [T_start.nodes; q_new];
        T_start.parent = [T_start.parent; idx_near];
        
        % 检查是否能连接终点树 T_goal
        [dist, idx_goal_near] = min(pdist2(T_goal.nodes, q_new));
        if dist < connect_thresh  % 两棵树相遇
            found_path = true;
            connect_node_start = size(T_start.nodes, 1);
            connect_node_goal = idx_goal_near;
            fprintf('RRTConnect找到路径！迭代次数：%d\n', iter);
            break;
        end
    end
    
    % ===== 第二步：扩展终点树 T_goal（反向扩展）=====
    % 用起点树的新点作为目标，扩展终点树
    q_target = T_start.nodes(end, :);
    [~, idx_goal_near] = min(pdist2(T_goal.nodes, q_target));
    q_goal_near = T_goal.nodes(idx_goal_near, :);
    direction = q_target - q_goal_near;
    if norm(direction) > 0
        q_goal_new = q_goal_near + direction/norm(direction)*step;
    else
        continue;
    end
    % 检查碰撞
    if norm(q_goal_new - obstacle(1:2)) > obstacle(3)
        T_goal.nodes = [T_goal.nodes; q_goal_new];
        T_goal.parent = [T_goal.parent; idx_goal_near];
        
        % 再次检查是否相遇
        [dist, idx_start_near] = min(pdist2(T_start.nodes, q_goal_new));
        if dist < connect_thresh
            found_path = true;
            connect_node_start = idx_start_near;
            connect_node_goal = size(T_goal.nodes, 1);
            fprintf('RRTConnect找到路径！迭代次数：%d\n', iter);
            break;
        end
    end
    
    % 交换两棵树（加速收敛）
    temp = T_start; T_start = T_goal; T_goal = temp;
end

% 4. 拼接最终路径（起点树路径 + 终点树反向路径）
path = [];
if found_path
    % 追溯起点树到相遇点的路径
    path_start = [];
    current = connect_node_start;
    while current ~= 0
        path_start = [T_start.nodes(current, :); path_start];
        current = T_start.parent(current);
    end
    % 追溯终点树到相遇点的路径（反向）
    path_goal = [];
    current = connect_node_goal;
    while current ~= 0
        path_goal = [path_goal; T_goal.nodes(current, :)];
        current = T_goal.parent(current);
    end
    % 拼接路径（去掉重复的相遇点）
    %path = [path_start; path_goal(2:end, :)];
    path = [path_start; path_goal];
else
    fprintf('RRTConnect未找到路径！\n');
end

% 5. 绘图可视化
figure; hold on; grid on;
% 绘制两棵搜索树
plot(T_start.nodes(:,1), T_start.nodes(:,2), 'b.', 'DisplayName', '起点树');
plot(T_goal.nodes(:,1), T_goal.nodes(:,2), 'm.', 'DisplayName', '终点树');
% 绘制树的分支
for i = 2:size(T_start.nodes,1)
    plot(T_start.nodes([T_start.parent(i),i],1), T_start.nodes([T_start.parent(i),i],2), 'b-', 'LineWidth', 1,'HandleVisibility','off');
end
for i = 2:size(T_goal.nodes,1)
    plot(T_goal.nodes([T_goal.parent(i),i],1), T_goal.nodes([T_goal.parent(i),i],2), 'm-', 'LineWidth',1,'HandleVisibility','off');
end
% 绘制障碍、起点、终点
rectangle('Position', [obstacle(1)-obstacle(3), obstacle(2)-obstacle(3), 2*obstacle(3), 2*obstacle(3)], ...
          'Curvature', [1,1], 'FaceColor', [0.7,0.7,0.7]);
plot(start(1), start(2), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g', 'DisplayName', '起点');
plot(goal(1), goal(2), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r', 'DisplayName', '终点');
% 绘制最终路径（黄色粗线）
if ~isempty(path)
    plot(path(:,1), path(:,2), 'y-', 'LineWidth', 0.8, 'DisplayName', '最终路径');
end
title('RRTConnect算法演示（双向搜索）');
xlabel('关节1角度（°）'); ylabel('关节2角度（°）');
legend('Location', 'best');