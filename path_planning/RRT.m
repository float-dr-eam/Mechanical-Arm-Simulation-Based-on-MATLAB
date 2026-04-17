% 2D RRT 算法案例（模拟七轴机器人 C-Space 避障）【新增最终路径高亮】
clear; clc; close all;

% 1. 定义参数（对应 C-Space 边界、障碍、步长）
x_min = 0; x_max = 10;  % C-Space X 轴（如关节1角度范围）
y_min = 0; y_max = 10;  % C-Space Y 轴（如关节2角度范围）
start = [1, 1];        % 起点（初始姿态：关节1=1°, 关节2=1°）
goal = [9, 9];         % 终点（目标姿态：关节1=9°, 关节2=9°）
obstacle = [5,5,2];    % 障碍（C-Space 中的障碍区域：中心(5,5)，半径2）
step = 0.5;             % 扩展步长（每次关节角度变化0.5°）
max_iter = 1000;        % 最大迭代次数

% 2. 初始化搜索树（新增parent数组，记录每个节点的父节点索引）
tree.nodes = start;     % 树的节点（已探索的姿态）
tree.parent = 0;      % 父节点索引：起点无父节点，记为0
found_goal = false;     % 是否找到终点标志
goal_node_idx = 0;      % 终点节点的索引

% 3. RRT 核心循环
for iter = 1:max_iter
    % 随机采样 C-Space 中的点
    if rand() < 0.1  % 10% 概率直接采样目标点（加速收敛）
        q_rand = goal;
    else
        q_rand = [x_min + rand()*(x_max-x_min), y_min + rand()*(y_max-y_min)];
    end
    
    % 找树中离 q_rand 最近的点 q_near
    [~, idx_near] = min(pdist2(tree.nodes, q_rand));
    q_near = tree.nodes(idx_near, :);
    
    % 从 q_near 向 q_rand 扩展一步，得到 q_new（避免除以0）
    direction = q_rand - q_near;
    if norm(direction) == 0
        continue;  % 采样点和近点重合，跳过
    end
    q_new = q_near + direction/norm(direction)*step;
    
    % 检查 q_new 是否碰撞（是否在障碍区域内）
    if norm(q_new - obstacle(1:2)) > obstacle(3)
        % 无碰撞，加入搜索树
        tree.nodes = [tree.nodes; q_new];
        tree.parent = [tree.parent; idx_near];  % 记录新节点的父节点
        
        % 检查是否到达目标
        if norm(q_new - goal) < 0.5
            fprintf('找到路径！迭代次数：%d\n', iter);
            found_goal = true;
            goal_node_idx = size(tree.nodes, 1);  % 记录终点节点索引
            break;
        end
    end
end

% 4. 追溯并提取最终路径（核心新增逻辑）
path = [];
if found_goal && goal_node_idx > 0
    current_idx = goal_node_idx;
    % 从终点往回遍历父节点，直到起点（父节点为0）
    while current_idx ~= 0
        path = [tree.nodes(current_idx, :); path];  % 倒序拼接路径
        current_idx = tree.parent(current_idx);     % 跳转到父节点
    end
else
    fprintf('未找到有效路径！\n');
end

% 5. 绘制结果（含最终路径高亮）
figure; hold on; grid on;
% 绘制搜索树（蓝色点+细线）
plot(tree.nodes(:,1), tree.nodes(:,2), 'b.');  % 搜索树节点
for i = 2:size(tree.nodes, 1)  % 遍历所有节点，绘制父子连接
    plot(tree.nodes([tree.parent(i), i], 1), tree.nodes([tree.parent(i), i], 2), 'b-', 'LineWidth', 0.5);
end
% 绘制障碍区域（兼容旧版MATLAB）
rectangle('Position', [obstacle(1)-obstacle(3), obstacle(2)-obstacle(3), 2*obstacle(3), 2*obstacle(3)], ...
          'Curvature', [1,1], 'FaceColor', [0.7,0.7,0.7]);
% 绘制起点和终点
plot(start(1), start(2), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');  % 起点
plot(goal(1), goal(2), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');    % 终点
% 绘制最终路径（黄色粗线，核心高亮）
if ~isempty(path)
    plot(path(:,1), path(:,2), 'y-', 'LineWidth', 3);  % 黄色粗线标注路径
    plot(path(:,1), path(:,2), 'yo', 'MarkerSize', 4); % 路径顶点标记
end

title('2D RRT 算法演示（黄线为最终安全路径）');
xlabel('关节1角度（°）'); ylabel('关节2角度（°）');
%legend('搜索树节点','搜索树分支','障碍区域','起点','终点','最终安全路径','路径顶点','Location','best');