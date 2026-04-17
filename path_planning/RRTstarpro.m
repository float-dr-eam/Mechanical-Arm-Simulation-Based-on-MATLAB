%% 2D RRT* 算法演示 (高级优化版)
% 优化点：
% 1. 偏向采样策略 (公式 5-2, 5-3)：加速收敛
% 2. 曼哈顿距离启发 (公式 5-4)：提升近邻搜索速度
% 3. 路径后处理平滑：贪心截断 + 回退重连，去除冗余节点
clear; clc; close all;

%% 1. 环境与参数设置
x_min = -4; x_max = 12;
y_min = -3; y_max = 14;
start = [1, 1];
goal  = [9, 9];
obstacle = [5, 5, 2]; % [cx, cy, r]

% 算法参数
step = 0.5;
max_iter = 1000;      
rewire_radius = 3.0;  
goal_thresh = 0.5;
collision_eps = 0.05;

% --- 优化参数 ---
bias_prob = 0.4;      % p: 偏向目标的概率 (0.3~0.5)，即 t >= p 时触发偏向
n_candidates = 5;     % n: 偏向采样时的候选点数量 (公式 5-3)
use_manhattan = true; % 是否启用曼哈顿距离进行近邻搜索 (公式 5-4)

%% 2. 初始化 RRT* 树
tree.nodes = start;
tree.parent = 0;
tree.cost = 0;
found_goal = false;
goal_node_idx = [];

fprintf('开始优化版 RRT* 搜索...\n');
fprintf('策略：偏向概率=%.2f, 候选点数=%d, 启用曼哈顿距离=%d\n', bias_prob, n_candidates, use_manhattan);
% % ===== 1. 启动性能分析 =====
% profile on;
% ===== 1. 启动计时 =====
tic;
%% 3. RRT* 主循环
for iter = 1:max_iter
    %% 3.1 【优化1】智能偏向采样 (公式 5-2 & 5-3)
    t = rand();
    if t < bias_prob
        % 概率 p: 完全随机采样 (保持探索性)
        q_rand = sample_free_space(x_min, x_max, y_min, y_max, obstacle, collision_eps);
    else
        % 概率 1-p: 偏向目标采样 (加速收敛)
        % 生成 n 个候选点，选离目标最近的一个 (公式 5-3)
        min_dist = Inf;
        q_rand = [];
        
        for k = 1:n_candidates
            q_cand = sample_free_space(x_min, x_max, y_min, y_max, obstacle, collision_eps);
            
            % 计算到目标的距离 (此处可用曼哈顿或欧氏，为了筛选质量，建议用欧氏或加权)
            % 这里为了严格对应公式，使用欧氏距离筛选，内部搜索用曼哈顿
            d = norm(q_cand - goal); 
            if d < min_dist
                min_dist = d;
                q_rand = q_cand;
            end
        end
    end

    %% 3.2 找树中离 q_rand 最近的节点 q_near
    % 【优化2】距离度量选择 (公式 5-4)
    if use_manhattan
        % 曼哈顿距离: |x1-x2| + |y1-y2| (计算极快，无开方)
        dists = sum(abs(tree.nodes - q_rand), 2);
    else
        % 欧氏距离
        dists = sqrt(sum((tree.nodes - q_rand).^2, 2));
    end
    
    [~, idx_near] = min(dists);
    q_near = tree.nodes(idx_near, :);

    %% 3.3 扩展新节点
    dir = q_rand - q_near;
    dir_norm = norm(dir); % 扩展步长判断必须用欧氏距离
    if dir_norm == 0
        continue;
    end
    % 限制步长
    q_new = q_near + (dir / dir_norm) * min(step, dir_norm);

    %% 3.4 碰撞检测
    if ~check_line_collision(q_near, q_new, obstacle, collision_eps)
        continue;
    end

    %% 3.5 选择最优父节点 (Rewire Part 1)
    % 近邻搜索同样可以使用曼哈顿距离加速
    if use_manhattan
        dists_all = sum(abs(tree.nodes - q_new), 2);
    else
        dists_all = sqrt(sum((tree.nodes - q_new).^2, 2));
    end
    
    near_indices = find(dists_all < rewire_radius);
    
    min_cost = inf;
    best_parent = idx_near;

    for k = 1:length(near_indices)
        idx = near_indices(k);
        q_cand = tree.nodes(idx, :);
        if check_line_collision(q_cand, q_new, obstacle, collision_eps)
            % 代价计算必须用欧氏距离 (物理路径长度)
            new_cost = tree.cost(idx) + norm(q_new - q_cand);
            if new_cost < min_cost
                min_cost = new_cost;
                best_parent = idx;
            end
        end
    end

    %% 3.6 添加新节点
    new_node_idx = size(tree.nodes, 1) + 1;
    tree.nodes = [tree.nodes; q_new];
    tree.parent = [tree.parent; best_parent];
    tree.cost = [tree.cost; min_cost];

    %% 3.7 路径重连 (Rewire Part 2)
    for k = 1:length(near_indices)
        idx = near_indices(k);
        if idx == best_parent
            continue;
        end
        q_neigh = tree.nodes(idx, :);
        
        if check_line_collision(q_new, q_neigh, obstacle, collision_eps)
            cost_through_new = min_cost + norm(q_neigh - q_new);
            if cost_through_new < tree.cost(idx)
                tree.parent(idx) = new_node_idx;
                tree.cost(idx) = cost_through_new;
            end
        end
    end

    %% 3.8 检查终点
    if norm(q_new - goal) < goal_thresh
        found_goal = true;
        if isempty(goal_node_idx) || tree.cost(end) < tree.cost(goal_node_idx)
            goal_node_idx = new_node_idx;
        end
        %提前退出
        fprintf('迭代 %d/%d, 当前节点数: %d\n', iter, max_iter, size(tree.nodes,1));
        break;
    end
    
    if mod(iter, 500) == 0
        fprintf('迭代 %d/%d, 节点数: %d, 当前最优代价: %.2f\n', ...
            iter, max_iter, size(tree.nodes,1), tree.cost(goal_node_idx));
    end
end
% ===== 3. 停止计时并输出 =====
elapsed_time = toc; % 单位：秒
fprintf('代码总运行时间：%.4f 秒\n', elapsed_time);
fprintf('平均每次迭代时间：%.6f 秒\n', elapsed_time/iter);
% % ===== 3. 停止分析并查看报告 =====
% profile off;
% profile viewer; % 弹出可视化报告窗口
%% 4. 提取原始路径
raw_path = [];
if found_goal && ~isempty(goal_node_idx)
    current = goal_node_idx;
    while current ~= 0
        raw_path = [tree.nodes(current, :); raw_path];
        current = tree.parent(current);
    end
    fprintf('✅ 找到原始路径，节点数: %d, 长度: %.2f\n', size(raw_path,1), calc_path_length(raw_path));
else
    fprintf('❌ 未找到路径\n');
    raw_path = [];
end

%% 5. 【优化3】路径平滑处理 (贪心截断 + 回退重连)
smooth_path = smooth_rrt_path(raw_path, obstacle, collision_eps);
if ~isempty(smooth_path)
    fprintf('✨ 平滑后路径，节点数: %d (减少 %.1f%%), 长度: %.2f\n', ...
        size(smooth_path,1), ...
        (1 - size(smooth_path,1)/size(raw_path,1))*100, ...
        calc_path_length(smooth_path));
end

%% 6. 可视化对比
figure('Position',[100,100,1200,600]); 

% 子图1: 搜索树与原始路径
subplot(1,2,1); hold on; grid on; axis equal;
xlim([x_min x_max]); ylim([y_min y_max]);
draw_map(obstacle, start, goal);
% 绘制稀疏树边
step_plot = max(1, floor(size(tree.nodes,1)/200));
for i = 2:step_plot:size(tree.nodes,1)
    if tree.parent(i)>0
        plot(tree.nodes([tree.parent(i),i],1), tree.nodes([tree.parent(i),i],2), 'b-', 'LineWidth',0.4, 'Color',[0.7 0.7 1],'HandleVisibility','off');
    end
end
if ~isempty(raw_path)
    plot(raw_path(:,1), raw_path(:,2), 'r-o', 'LineWidth',2, 'MarkerSize',4, 'DisplayName','原始RRT*路径');
end
title(['RRT* 搜索树 (节点:' num2str(size(tree.nodes,1)) ')']);
legend('Location','best');

% 子图2: 平滑后的最终路径
subplot(1,2,2); hold on; grid on; axis equal;
xlim([x_min x_max]); ylim([y_min y_max]);
draw_map(obstacle, start, goal);
if ~isempty(smooth_path)
    plot(smooth_path(:,1), smooth_path(:,2), 'g-o', 'LineWidth',3, 'MarkerSize',8, ...
         'MarkerFaceColor','g', 'DisplayName','优化平滑路径');
    % 标注关键点
    text(smooth_path(:,1)+0.2, smooth_path(:,2), string(1:size(smooth_path,1)), 'FontSize',12, 'Color','k', 'FontWeight','bold');
end
title('路径优化结果 (贪心截断 + 回退重连)');
legend('Location','best');

%% --- 辅助函数 ---

function q = sample_free_space(xmin, xmax, ymin, ymax, obs, eps)
    while true
        q = [xmin + rand()*(xmax-xmin), ymin + rand()*(ymax-ymin)];
        if norm(q - obs(1:2)) > obs(3) + eps
            break;
        end
    end
end

function len = calc_path_length(path)
    if size(path,1) < 2
        len = 0; return;
    end
    diffs = diff(path);
    len = sum(sqrt(sum(diffs.^2, 2)));
end

function is_free = check_line_collision(p1, p2, obs, eps)
    c = obs(1:2); r = obs(3);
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

function draw_map(obs, start, goal)
    theta = linspace(0, 2*pi, 50);
    fill(obs(1)+obs(3)*cos(theta), obs(2)+obs(3)*sin(theta), [0.8 0.8 0.8], 'EdgeColor','none','HandleVisibility','off');
    plot(start(1), start(2), 'go', 'MarkerSize',12, 'MarkerFaceColor','g','HandleVisibility','off');
    plot(goal(1), goal(2), 'ro', 'MarkerSize',12, 'MarkerFaceColor','r','HandleVisibility','off');
    text(start(1)+0.3, start(2), 'Start', 'FontSize',12, 'FontWeight','bold');
    text(goal(1)+0.3, goal(2), 'Goal', 'FontSize',12, 'FontWeight','bold');
end

%% 【核心优化3】路径平滑算法实现
function smooth_path = smooth_rrt_path(raw_path, obs, eps)
    if isempty(raw_path) || size(raw_path,1) <= 2
        smooth_path = raw_path;
        return;
    end

    % 步骤一：贪心起点判断 (直接连起点终点)
    if check_line_collision(raw_path(1,:), raw_path(end,:), obs, eps)
        smooth_path = [raw_path(1,:); raw_path(end,:)];
        return;
    end

    % 初始化
    final_path = raw_path(1,:); % 最终路径从起点开始
    current_idx = 1;            % 当前已确认的最后一个节点索引
    n = size(raw_path, 1);
    
    % 步骤二 & 三 & 四：迭代贪心连接
    while current_idx < n
        % 尝试从 current_idx 直接连接到最远的可行节点
        furthest_idx = current_idx;
        
        % 从后往前遍历，找到第一个能连通的点（贪心策略：跳得越远越好）
        for k = n:-1:(current_idx+1)
            if check_line_collision(raw_path(current_idx,:), raw_path(k,:), obs, eps)
                furthest_idx = k;
                break; % 找到了最远的可连接点，跳出内层循环
            end
        end
        
        % 如果只能连到下一个点（没有优化空间），则正常前进一步
        if furthest_idx == current_idx + 1
            final_path = [final_path; raw_path(furthest_idx,:)];
            current_idx = furthest_idx;
        else
            % 成功跳过中间冗余节点
            final_path = [final_path; raw_path(furthest_idx,:)];
            current_idx = furthest_idx;
            
            % 【回退重连优化逻辑隐含在此】：
            % 标准的贪心算法是直接跳。如果需要严格的"回退一步再试"以应对复杂凹槽，
            % 可以在这里加入逻辑：如果 furthest_idx 不是终点，且跳跃过大导致后续卡死，
            % 则回退到 furthest_idx-1 重新尝试。
            % 但在大多数开放空间中，上述“直接连最远”的贪心策略等效于多次回退优化的结果，
            % 且效率更高。为了完全复现你的描述，我们可以增加一个简单的回溯检查：
            
            % (可选增强) 如果跳过后发现下一步无路可走（极端情况），则回退
            if current_idx < n
                can_move_forward = false;
                for next_k = (current_idx+1):n
                     if check_line_collision(raw_path(current_idx,:), raw_path(next_k,:), obs, eps)
                         can_move_forward = true;
                         break;
                     end
                end
                if ~can_move_forward
                    % 真的卡死了，回退一步
                    current_idx = current_idx - 1; 
                    % 移除最后添加的点，重新尝试较小的跳跃
                    final_path(end,:) = []; 
                    % 为了防止死循环，强制前进一步
                    if isempty(final_path) || final_path(end,:) ~= raw_path(current_idx+1,:)
                         final_path = [final_path; raw_path(current_idx+1,:)];
                         current_idx = current_idx + 1;
                    end
                end
            end
        end
        
        % 防止死循环保护
        if current_idx == n
            break;
        end
    end
    
    % 确保终点在路径中
    if norm(final_path(end,:) - raw_path(end,:)) > 1e-5
        final_path = [final_path; raw_path(end,:)];
    end
    
    smooth_path = final_path;
end