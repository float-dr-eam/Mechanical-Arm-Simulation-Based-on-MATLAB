% 七轴机械臂逆运动学求解
% 使用迭代法求解七轴机械臂的逆运动学问题
clc;
clear;

% 创建七轴机械臂模型
fprintf('=== 七轴机械臂配置空间路径规划 ===\n');
% 1. 定义变换参数
T_S0_to_R0 = dh_matrix(0, -pi/2, 0.0698, -pi/2);  % S0->R0变换
T_S0_to_L0 = dh_matrix(0, pi/2, 0.0698, pi/2);    % S0->L0变换

% 2. 创建机械臂对象
right_arm = create_human_robot('right');
left_arm = create_human_robot('left');

% --- 障碍物定义 ---
% 将所有障碍物信息封装到一个结构体数组中
obstacles = [];

% 圆柱障碍物
obstacles(end+1).type = 'cylinder';
obstacles(end).params.C = [0.1, 0.58, -0.1];  % 圆柱起点
obstacles(end).params.D = [0.3, 0.58, -0.1];  % 圆柱终点
obstacles(end).params.radius = 0.08;           % 圆柱半径
obstacles(end).params.color = [0.8, 0.3, 0.3]; % 绘制颜色
obstacles(end).params.alpha = 0.6;             % 透明度

% 身体障碍物（长方体）
obstacles(end+1).type = 'cuboid-body';
obstacles(end).params.vertices = human_body_vertices(); % 8x3 顶点矩阵
obstacles(end).params.color = [0.5, 0.5, 0.5]; % 绘制颜色
obstacles(end).params.alpha = 0.7;             % 透明度

width = 0.4;  % X方向宽度
depth = 0.4;  % Y方向厚度
height = -0.2; % Z方向高度
x0 = -0.4;
y0 = 0.5;
z0 = -0.1;
vertices = generate_cuboid_vertices(x0, y0, z0, width, depth, height);
obstacles(end+1).type = 'cuboid';
obstacles(end).params.vertices = vertices; % 8x3 顶点矩阵
obstacles(end).params.color = [0.5, 0.5, 0.5]; % 绘制颜色
obstacles(end).params.alpha = 0.7;             % 透明度

% 示例：可以轻松添加更多障碍物
obstacles(end+1).type = 'sphere';
obstacles(end).params.center = [-0.2, 0.25, 0.1];
obstacles(end).params.radius = 0.1;
obstacles(end).params.color = [0.1, 0.8, 0.1];
obstacles(end).params.alpha = 0.5;


% 设置目标位姿
target_pose_right = transl(0.0, -0.216, 0.45) * trotz(90);
target_pose_right = T_S0_to_R0*target_pose_right;

% 3. 定义关节角度
q_right = [0, 0, 0, 0, 0, 0, 0];  % 右臂默认姿态
q_left = [0, 0, 0, 0, 0, 0, 0];   % 左臂目标姿态

% 4. 设置绘图环境
setup_plot_environment('双机械臂统一坐标系可视化');
% 5. 计算连杆点并绘制机械臂、绘制身体模型
draw_human_body(q_left,q_right);
draw_obstacles(obstacles);

% 设置逆运动学参数
ik_params = struct();
ik_params.max_iter = 200;
ik_params.tol_pos = 1e-4;
ik_params.tol_ori = 1e-4;
ik_params.k_obs = 100;
ik_params.d_safe = 0.15;
ik_params.d_critical = 0.01;

% 设置RRT*参数
rrt_params = struct();
rrt_params.max_iter = 1000;
rrt_params.step_size = 0.5;
rrt_params.step_scale_factor = 10;
rrt_params.rewire_radius = 0.9;
rrt_params.animate = true; % 为true以显示动画

% 右臂路径规划
start_config_right = [0, 0, 0, 0, 0, 0, 0];
[best_q_right, success_right, best_error_right] = inverse_kinematics_solve_multi_init(right_arm, target_pose_right, T_S0_to_R0, obstacles, ik_params);

if success_right
    [smooth_path_right, found_path_right, connection_info_right, Tree_A_right, Tree_B_right] = rrt_star_planner(right_arm, start_config_right, best_q_right, obstacles, T_S0_to_R0, rrt_params);
    process_path_result(smooth_path_right, right_arm, obstacles, T_S0_to_R0, rrt_params, Tree_A_right, Tree_B_right);
else
    fprintf('❌ 逆运动学求解失败，无法进行路径规划\n');
end




%%
function process_path_result(smooth_path, robot, obstacles, T_base_to_robot, params, Tree_A, Tree_B)
    % PROCESS_PATH_RESULT 处理路径规划结果，包括可视化和错误分析

    % 设置默认参数
    if ~isfield(params, 'animate')
        params.animate = false;
    end

    if isempty(smooth_path)
        % 路径规划失败，进行错误分析
        fprintf('❌ 路径规划失败\n');

        % 诊断报告
        fprintf('\n=== 🌲 双树状态诊断报告 ===\n');
        num_nodes_A = size(Tree_A.nodes, 1);
        num_nodes_B = size(Tree_B.nodes, 1);
        fprintf('📊 节点统计:\n');
        fprintf('   Tree_A (Start): %d 个节点\n', num_nodes_A);
        fprintf('   Tree_B (Goal) : %d 个节点\n', num_nodes_B);

        % 计算两棵树之间的最小距离
        if num_nodes_A > 0 && num_nodes_B > 0
            min_dist = inf;
            idx_A_closest = -1;
            idx_B_closest = -1;

            % 计算所有节点对之间的距离（简化版）
            limit_A = min(num_nodes_A, 2000);
            limit_B = min(num_nodes_B, 2000);

            for i = 1:limit_A
                diff = Tree_B.nodes(1:limit_B, :) - Tree_A.nodes(i, :);
                dists = sqrt(sum(diff.^2, 2));
                [d_min, idx_b] = min(dists);
                if d_min < min_dist
                    min_dist = d_min;
                    idx_A_closest = i;
                    idx_B_closest = idx_b;
                end
            end

            fprintf('📏 接近程度分析:\n');
            fprintf('   两树最近节点距离: %.4f m (%.2f cm)\n', min_dist, min_dist*100);
            fprintf('   Tree_A 最近节点索引: %d (坐标: [%s])\n', idx_A_closest, ...
                strjoin(string(Tree_A.nodes(idx_A_closest, :)), ', '));
            fprintf('   Tree_B 最近节点索引: %d (坐标: [%s])\n', idx_B_closest, ...
                strjoin(string(Tree_B.nodes(idx_B_closest, :)), ', '));

            % 诊断结论
            if min_dist < params.step_size * 1.5
                fprintf('💡 诊断: 两棵树非常接近 (距离 < 1.5 倍步长)。\n');
                fprintf('   原因推测: 连接处的局部碰撞检测失败。可能是狭窄通道或安全裕度设置过大。\n');
            elseif min_dist > params.step_size * 5
                fprintf('💡 诊断: 两棵树相距甚远。\n');
                fprintf('   原因推测: 采样率不足、障碍物完全阻断、或迭代次数太少。\n');
            else
                fprintf('💡 诊断: 两棵树正在相互靠近，但未达到连接阈值。\n');
            end
        else
            fprintf('⚠️ 警告: 其中一棵树为空，无法计算距离。\n');
        end

        fprintf('===========================\n\n');
        % % 诊断可视化
        % if min_dist < inf
        %     figure('Name', 'RRT* Failure Analysis');
        %     scatter3(Tree_A.nodes(:,1), Tree_A.nodes(:,2), Tree_A.nodes(:,3), 1, 'b.', 'DisplayName', 'Tree A');
        %     hold on;
        %     scatter3(Tree_B.nodes(:,1), Tree_B.nodes(:,2), Tree_B.nodes(:,3), 1, 'r.', 'DisplayName', 'Tree B');
        % 
        %     % 高亮显示最近的两点
        %     plot3([Tree_A.nodes(idx_A_closest,1), Tree_B.nodes(idx_B_closest,1)], ...
        %           [Tree_A.nodes(idx_A_closest,2), Tree_B.nodes(idx_B_closest,2)], ...
        %           [Tree_A.nodes(idx_A_closest,3), Tree_B.nodes(idx_B_closest,3)], ...
        %           'k-', 'LineWidth', 2, 'DisplayName', 'Min Distance');
        %     plot3(Tree_A.nodes(idx_A_closest,1), Tree_A.nodes(idx_A_closest,2), Tree_A.nodes(idx_A_closest,3), 'go', 'MarkerSize', 10, 'LineWidth', 2);
        %     plot3(Tree_B.nodes(idx_B_closest,1), Tree_B.nodes(idx_B_closest,2), Tree_B.nodes(idx_B_closest,3), 'mo', 'MarkerSize', 10, 'LineWidth', 2);
        % 
        %     legend; grid on; axis equal;
        %     title(sprintf('规划失败 - 最近距离 %.2f cm', min_dist*100));
        % end
    else
        % 路径规划成功
        fprintf('✅ 路径规划成功！\n');

        % 可视化路径
        if params.animate
            visualize_path_animation(robot, smooth_path, T_base_to_robot, obstacles, true, 1);
        end

        % 绘制关节角度轨迹
        figure('Name', '规划关节角度轨迹');
        time_steps = 0 : size(smooth_path, 1) - 1;
        for i = 1:7
            subplot(4, 2, i); % 4行2列布局
            plot(time_steps, smooth_path(:, i) * 180/pi); % 转换为度
            title(sprintf('Joint %d Angle', i));
            xlabel('Path Step'); ylabel('Angle (degrees)');
            grid on;
            if i == 7 % 最后一个子图画在一起
                subplot(4, 2, 8);
                plot(time_steps, smooth_path * 180/pi);
                title('All Joint Angles');
                xlabel('Path Step'); ylabel('Angle (degrees)');
                legend('J1', 'J2', 'J3', 'J4', 'J5', 'J6', 'J7', 'Location', 'northeastoutside');
                grid on;
            end
        end
        sgtitle('Smoothed Path Joint Trajectories');
    end
end

function [smooth_path, found_path, connection_info, Tree_A, Tree_B] = rrt_star_planner(robot, start_config, goal_config, obstacles, T_base_to_robot, params)
    % RRT_STAR_PLANNER 使用双向RRT*算法进行路径规划
    
    % 设置默认参数
    if ~isfield(params, 'max_iter')
        params.max_iter = 1000;
    end
    if ~isfield(params, 'step_size')
        params.step_size = 0.5;
    end
    if ~isfield(params, 'step_scale_factor')
        params.step_scale_factor = 10;
    end
    if ~isfield(params, 'rewire_radius')
        params.rewire_radius = 0.9;
    end
    
    % 关节限位
    q_min = zeros(1, 7); q_max = zeros(1, 7);
    for i = 1:7
        q_min(i) = robot.links(i).qlim(1);
        q_max(i) = robot.links(i).qlim(2);
    end
    
    % 初始化两棵树
    Tree_A.nodes = start_config; Tree_A.parent = 0; Tree_A.cost = 0;
    Tree_B.nodes = goal_config; Tree_B.parent = 0; Tree_B.cost = 0;
    
    found_path = false;
    connection_info = struct('tree_id', [], 'node_a_idx', [], 'node_b_idx', [], 'connection_cost', []);
    
    tic; % 开始计时
    t=0;m=0;
    % 双向RRT*主循环
    for iter = 1:params.max_iter
        % 选择生长的树 (轮流)
        grow_tree_A = mod(iter, 2) == 1;
        
        if grow_tree_A
            tree_main = Tree_A; tree_other = Tree_B; tree_id = 'A';
        else
            tree_main = Tree_B; tree_other = Tree_A; tree_id = 'B';
        end
        
        % 随机采样 (引入目标偏置)
        goal_bias_prob = 0.005;
        p_val = rand();
        
        if p_val < goal_bias_prob
            % 以小概率直接选择目标点
            q_rand = tree_other.nodes(1, :);
        else
            % 随机采样
            q_rand = generate_random(robot);
        end
        
        % 从 main 树找最近节点
        dists_main = sqrt(sum((tree_main.nodes - repmat(q_rand, size(tree_main.nodes,1), 1)).^2, 2));
        [~, nn_idx] = min(dists_main);
        q_near_main = tree_main.nodes(nn_idx, :);
        
        % 朝 q_rand 方向扩展
        dir = q_rand - q_near_main;
        dir_norm = norm(dir);
        if dir_norm == 0, continue; end
        q_dir = q_near_main + (dir / dir_norm) * min(params.step_size, dir_norm);
        
        % 碰撞检测
        is_free = isCollisionFreeInCspace(robot, q_near_main, q_dir, obstacles, T_base_to_robot, params.step_scale_factor);
        if is_free==-1% 检测到碰撞2、3，尝试利用冗余自由度调整关节角度
            t=t+1;
            % fprintf('2、3节点碰撞\n');
            % 计算雅可比矩阵
            J = robot.jacob0(q_dir);
            
            % 计算零空间投影矩阵
            J_pinv = compute_pseudoinverse(J);
            N = eye(7) - J_pinv * J;
            
            % 利用零空间投影调整关节角度
            q_dir_adjusted = q_dir;
            for i = 1:10
                % 计算当前关节角度的障碍物梯度
                z = compute_obstacle_gradient(q_dir_adjusted, robot, obstacles, 100, 0.15, T_base_to_robot);
               
                % 计算零空间调整
                dq_null = N * z;
                
                % 应用调整
                q_dir_adjusted = q_dir_adjusted + 0.1 * dq_null';
                
                % 检查是否无碰撞
                isfree=isCollisionFreeInCspace(robot, q_near_main, q_dir_adjusted, obstacles, T_base_to_robot, params.step_scale_factor);
                if isfree==1
                     break;
                end
            end
            
            % 如果调整后无碰撞，使用调整后的关节角度
            isfree=isCollisionFreeInCspace(robot, q_near_main, q_dir_adjusted, obstacles, T_base_to_robot, params.step_scale_factor);
            if isfree==1    
                q_dir = q_dir_adjusted;
                m=m+1;
                % fprintf('找到新无碰撞节点\n');
            else
                continue; % 仍然有碰撞，丢弃此扩展
            end
        elseif is_free==0% 碰撞1、4，丢弃此扩展
            continue; 
        end
        
        % 选择最优父节点
        dists_all_main = sqrt(sum((tree_main.nodes - repmat(q_dir, size(tree_main.nodes,1), 1)).^2, 2));
        near_indices_main = find(dists_all_main < params.rewire_radius);
        
        min_cost = tree_main.cost(nn_idx) + norm(q_dir - q_near_main);
        best_parent_main = nn_idx;
        
        for k = 1:length(near_indices_main)
            idx = near_indices_main(k);
            q_cand_main = tree_main.nodes(idx, :);
            isfree=isCollisionFreeInCspace(robot, q_cand_main, q_dir, obstacles, T_base_to_robot, params.step_scale_factor);
            if isfree==1     
                new_cost = tree_main.cost(idx) + norm(q_dir - q_cand_main);
                if new_cost < min_cost
                    min_cost = new_cost;
                    best_parent_main = idx;
                end
            end
        end
        
        % 添加新节点到 main 树
        new_node_idx_main = size(tree_main.nodes, 1) + 1;
        tree_main.nodes = [tree_main.nodes; q_dir];
        tree_main.parent = [tree_main.parent; best_parent_main];
        tree_main.cost = [tree_main.cost; min_cost];
        
        % 路径重连
        for k = 1:length(near_indices_main)
            idx = near_indices_main(k);
            if idx == best_parent_main, continue; end
            q_neigh_main = tree_main.nodes(idx, :);
            isfree=isCollisionFreeInCspace(robot, q_dir, q_neigh_main, obstacles, T_base_to_robot, params.step_scale_factor);
            if isfree==1    
                cost_through_new = min_cost + norm(q_neigh_main - q_dir);
                if cost_through_new < tree_main.cost(idx)
                    tree_main.parent(idx) = new_node_idx_main;
                    tree_main.cost(idx) = cost_through_new;
                end
            end
        end
        
        % 尝试连接两树
        dists_other = sqrt(sum((tree_other.nodes - repmat(q_dir, size(tree_other.nodes,1), 1)).^2, 2));
        [~, nn_idx_other] = min(dists_other);
        q_near_other = tree_other.nodes(nn_idx_other, :);
        
        isfree=isCollisionFreeInCspace(robot, q_dir, q_near_other, obstacles, T_base_to_robot, params.step_scale_factor);
        if isfree==1
            connection_cost = min_cost + norm(q_near_other - q_dir);
            found_path = true;
            connection_info.tree_id = tree_id;
            if grow_tree_A
                connection_info.node_a_idx = new_node_idx_main;
                connection_info.node_b_idx = nn_idx_other;
            else
                connection_info.node_a_idx = nn_idx_other;
                connection_info.node_b_idx = new_node_idx_main;
            end
            connection_info.connection_cost = connection_cost;
            fprintf('迭代 %d: 两树在节点 %d (Tree_%s) 和节点 %d (Tree_%s) 处连接!\n', ...
                iter, new_node_idx_main, tree_id, nn_idx_other, char(setdiff('AB', tree_id)));
            fprintf('新无碰撞点/碰撞点=%d/%d\n',m,t)
            % 更新 Trees
            if grow_tree_A
                Tree_A = tree_main; Tree_B = tree_other;
            else
                Tree_B = tree_main; Tree_A = tree_other;
            end
            break;
        end
        
        % 更新 Trees
        if grow_tree_A
            Tree_A = tree_main; Tree_B = tree_other;
        else
            Tree_B = tree_main; Tree_A = tree_other;
        end
        
        if mod(iter, 100) == 0
            fprintf('迭代 %d/%d, Tree_A节点: %d, Tree_B节点: %d\n', ...
                iter, params.max_iter, size(Tree_A.nodes,1), size(Tree_B.nodes,1));
        end
    end
    
    elapsed_time = toc;
    fprintf('路径规划耗时: %.4f 秒\n', elapsed_time);
    
    % 提取并处理路径
    if found_path
        % 提取路径
        path_A = extract_path(Tree_A, connection_info.node_a_idx);
        path_B_rev = extract_path(Tree_B, connection_info.node_b_idx);
        path_B_rev = flipud(path_B_rev);
        planned_path_q = [path_A; path_B_rev];
        
        % 平滑路径
        smooth_path = smooth_path_in_cspace(planned_path_q, robot, obstacles, T_base_to_robot, 3,100);
        
        fprintf('规划路径长度: %d 个点 -> 平滑后: %d 个点\n', size(planned_path_q,1), size(smooth_path,1));
    else
        smooth_path = [];
    end
end


function [best_q, success, best_error] = inverse_kinematics_solve_multi_init(robot, target_pose, T_base_to_robot, obstacles, params)
    % INVERSE_KINEMATICS_SOLVE_MULTI_INIT 使用多初值策略求解逆运动学
    
    % 设置默认参数
    if ~isfield(params, 'max_iter')
        params.max_iter = 200;
    end
    if ~isfield(params, 'tol_pos')
        params.tol_pos = 1e-4;
    end
    if ~isfield(params, 'tol_ori')
        params.tol_ori = 1e-4;
    end
    if ~isfield(params, 'k_obs')
        params.k_obs = 100;
    end
    if ~isfield(params, 'd_safe')
        params.d_safe = 0.15;
    end
    if ~isfield(params, 'd_critical')
        params.d_critical = 0.01;
    end
    
    % 初始化
    best_q = zeros(1, 7); % 默认值
    best_error = inf;
    success = false;
    
    % 生成多个初始构型
    initial_configs = {
        [0, 0, 0, 0, 0, 0, 0];      % 展开姿态1
        [pi, 0, 0, 0, 0, 0, 0];      % 展开姿态2
        [-pi/2, 0, 0, 0, 0, 0, 0];   % 展开姿态3
        [pi/2, 0, 0, 0, 0, 0, 0];    % 展开姿态4
    };
    
    % 添加随机初始构型
    for i = 1:4
        initial_configs{end+1} = generate_random_config(robot);
    end
    
    % 尝试多个初始构型
    for i = 1:length(initial_configs)
        q0 = initial_configs{i};
        % 检查初始构型是否碰撞
        d_init = compute_link_to_obstacle_distance(q0, robot, obstacles, T_base_to_robot);
        if d_init < 0
            fprintf('初始构型%d碰撞，跳过\n', i);
            continue;
        end
        
        % 求解逆运动学
        [q_sol, current_success, final_error] = inverse_kinematics_solve(robot, target_pose, q0, T_base_to_robot, obstacles, params);
        
        if current_success && (final_error < best_error)
            best_q = q_sol;
            best_error = final_error;
            success = current_success;
            disp('逆运动学求解成功，找到无碰撞初始解！');
            disp('关节角度结果（弧度）:');
            disp(best_q);

            % 验证结果
            T_result = robot.fkine(best_q);
            T_result = T_base_to_robot * T_result.T;
            disp('目标位姿:');
            disp(target_pose);
            disp('求解结果位姿:');
            disp(T_result);

            p_current = T_result(1:3, 4);
            p_target = target_pose(1:3, 4);

            % 确保p_current和p_target是3x1列向量
            p_current = p_current(:);
            p_target = p_target(:);

            % 计算位置误差
            dp = p_target - p_current;  % 3×1列向量

            % 计算误差
            pos_error = norm(dp);
            disp(['位置误差: ', num2str(pos_error)]);
            %障碍物碰撞检测
            draw_obstacles(obstacles);
            link_points = get_link_points(robot, best_q, T_base_to_robot);
            plot_arm_structure_fixed(link_points, 'b', 'Arm');  % 自定义绘制函数（返回句柄）
            break;
        end
    end
end


%% 逆运动学求解函数
function [q_sol, success, final_error] = inverse_kinematics_solve(robot, T_target, q_init,T_trans, obstacles,params)
   
    % 参数设置
    max_iter = params.max_iter;
    tol_pos = params.tol_pos;
    tol_ori = params.tol_ori;
    %alpha_null = params.alpha_null;      % 零空间增益 (0.1~0.5)
    k_obs = params.k_obs;                % 避障斥力增益 (10~100)
    d_safe = params.d_safe;              % 安全距离 (0.05 = 5cm)
    d_critical =params.d_critical;
    lambda_max = 0.1;     % 最大阻尼因子
    sigma_0 = 100;       % 奇异值阈值 条件数阈值
    step_size = 0.5;      % 步长因子
    manipulability_threshold = 0.01; % 可操作度阈值ε
    %alpha = 0.03;  % 零空间任务权重
    %q_null = zeros(7,1);%零空间角度
    %k = 0.05;  % 增益系数    % 使用新的自运动计算方法
    q = q_init;
    success = false;
    error_history = zeros(1, max_iter);  % 预分配误差历史数组
    stagnation_count = 0;
    manipulability_history = zeros(1, max_iter); % 记录可操作度历史
    T_target=T_trans\T_target;%将统一基坐标变换为对应机械臂的基坐标系

    % 获取关节限位信息用于零空间优化
    q_min = zeros(7,1);
    q_max = zeros(7,1);
    for j = 1:7
        q_min(j) = robot.links(j).qlim(1);
        q_max(j) = robot.links(j).qlim(2);
    end
    
    % 迭代求解
    for i = 1:max_iter 
        d_min = compute_link_to_obstacle_distance(q, robot, obstacles, T_trans);
        % ========== 动态权重调整 ==========
        if d_min < d_critical
            % 危险区域：避障优先！
            alpha_task = 0.5;      % 降低主任务权重
            alpha_obs = 2;       % 提高避障权重
        elseif d_min < d_safe
            % 警告区域：平衡
            alpha_task = 0.7;
            alpha_obs = 1.0;
        else
            % 安全区域：主任务优先
            alpha_task = 1.0;
            alpha_obs = 0.5;
        end
        T_current = robot.fkine(q); % 计算当前位姿
        delta_x = compute_pose_error(T_current, T_target); % 计算位姿误差
        error_norm = norm(delta_x);
        error_history(i) = error_norm; 
        pos_err = delta_x(1:3);
        ori_err = delta_x(4:6);
        % 显示当前迭代信息
        if mod(i, 100) == 0 || i == 1
            disp(['迭代: ', num2str(i), ', 误差: ', num2str(error_norm)]);
        end
        
        % 检查是否收敛
        if norm(pos_err) < tol_pos && norm(ori_err) < tol_ori
            
            disp(['成功收敛! 迭代次数: ', num2str(i), ', 最终误差: ', num2str(error_norm)]);
            [collision_flag, ~, ~] = collision_detect_unified(robot, q, obstacles, T_trans);
            % error_history = error_history(1:i);  % 截断未使用的部分
            % manipulability_history = manipulability_history(1:i); % 截断可操作度历史
            if collision_flag == false
                success = true;
                q_sol = q;
                final_error = error_norm;
                return;
            else
                disp('碰撞');
            end
        end
        
        % 计算雅可比矩阵
        J = robot.jacob0(q);
        
        % 计算可操作度 O(θ) = √(det(J(θ)J^T(θ)))
        manipulability = sqrt(max(det(J*J'), 0)); % 确保在数值误差下不会得到负值
        manipulability_history(i) = manipulability;
        
        % 使用SVD分解获取奇异值
        [~, S, ~] = svd(J);
        
        % 获取最小奇异值
        singular_values = diag(S);
        if length(singular_values) < 6
            % 如果奇异值数量不足，在末尾补零
            singular_values = [singular_values; zeros(6-length(singular_values), 1)];
        end
        sigma1 = min(singular_values(1:6));  % 取最小奇异值
        sigma2 = max(singular_values(1:6));  % 取最大奇异值
        sigma = sigma2/sigma1;               % 条件数
        % 计算零空间投影矩阵和零空间优化
        % 计算归一化关节位置
        m = zeros(7,1);
        for j = 1:7
            m(j) = (q(j) - (q_max(j) + q_min(j))/2) / (q_max(j));
        end
        
        % 使用新的自运动计算方法
        % k = 0.05;  % 增益系数
        % q_null = zeros(7,1);
        % for j = 1:7
        %     % 避免m为0导致的问题
        %     m_safe = m(j);
        %     if abs(m_safe) < 1e-6
        %         m_safe = 1e-6 * sign(m_safe);
        %         if m_safe == 0
        %             m_safe = 1e-6;
        %         end
        %     end
        % 
        %     % 关节速度计算: k × ln((1+m)/m)
        %     if m_safe > 0
        %         q_null(j) = -k * log((1 + m_safe) / (1-m_safe));
        %     else
        %         q_null(j) = k * log((1 - m_safe) / (1-m_safe));
        %     end
        % end
        % 根据可操作度选择求解方法
        if manipulability > manipulability_threshold
            % 不处在奇异位置，使用标准伪逆法(式14)
            % J⁺ = J^T(JJ^T)^(-1)
            %J_pinv = J' / (J*J' + 1e-10*eye(6)); % 添加小量避免严格奇异
            J_pinv = compute_pseudoinverse(J);
            N = eye(7) - J_pinv * J;
            z = compute_obstacle_gradient(q, robot, obstacles, k_obs, d_safe, T_trans);
            
            % 更新关节角度（主任务 + 零空间优化）
            dq = alpha_task * J_pinv * delta_x + alpha_obs * N * z;
            
            if mod(i, 100) == 0
                disp(['可操作度: ', num2str(manipulability), ' > 阈值，使用标准伪逆法']);
            end
        else
            % 处在奇异位置，使用阻尼最小二乘法(式25)
            % 根据图片中的公式计算阻尼因子
            if sigma <= sigma_0
                lambda = 0;  % 非奇异区域，无需阻尼
            else
                lambda = lambda_max * (1 - sigma_0/sigma)^2;  % 奇异区域，动态调整阻尼因子
            end
            
            % 计算阻尼伪逆 J_D = J^T(JJ^T + λ²I)^(-1)
            J_pinv = J' /(J*J' + lambda^2*eye(6));

            %J_pinv = V / S * U';  % 阻尼伪逆
            
            % 计算零空间投影矩阵
            N = eye(7) - J_pinv * J;
            z = compute_obstacle_gradient(q, robot, obstacles, k_obs, d_safe, T_trans);
            
            % 更新关节角度（主任务 + 零空间优化）
            
            dq = alpha_task * J_pinv * delta_x + alpha_obs  * N * z;
            
            if mod(i, 50) == 0
                disp(['可操作度: ', num2str(manipulability), ' <= 阈值，使用阻尼最小二乘法']);
            end
        end
 
        % 检查是否陷入局部最小值
        if i > 10
            recent_errors = error_history(max(1, i-9):i);
            if std(recent_errors) < 1e-6  % 如果最近的误差变化很小
                stagnation_count = stagnation_count + 1;
                if stagnation_count > 5      % 连续多次陷入停滞
                    % 添加随机扰动
                    random_dq = (rand(7,1) - 0.5) * 0.1;  % 小幅随机扰动
                    dq = dq + N * random_dq;              % 在零空间添加扰动
                    disp('检测到局部最小值，添加随机扰动...');
                    stagnation_count = 0;  % 重置停滞计数器
                end
            else
                stagnation_count = 0;
            end
        end
        
        % 步长控制
        if norm(dq) > 0.5
            dq = 0.5 * dq / norm(dq);
        end
        
        % 更新关节角度
        q = q + step_size * dq';
        
        % 关节限位处理
        for j = 1:7
            if q(j) < robot.links(j).qlim(1)
                q(j) = robot.links(j).qlim(1);
            elseif q(j) > robot.links(j).qlim(2)
                q(j) = robot.links(j).qlim(2);
            end
        end
        
        % 检查是否发散
        if i > 10 && error_history(i) > 2 * error_history(i-10)
            disp('误差增大，算法可能发散，尝试减小步长...');
            step_size = step_size * 0.5;
            if step_size < 0.001
                disp('步长过小，算法终止');
                break;
            end
        end
    end
    
    % 记录最终误差
    final_error = error_norm;
    
    if ~success
        disp(['未收敛! 最大迭代次数: ', num2str(max_iter), ', 最终误差: ', num2str(error_norm)]);     
    end
    
     q_sol = q;
end
function z = compute_obstacle_gradient(q, robot, obstacles, k_obs, d_safe, T_base_to_S0)
    % 初始化梯度
    z = zeros(7, 1);
    % --- 2. 计算所有连杆到所有障碍物的最近距离 ---
    d_min = compute_link_to_obstacle_distance(q, robot, obstacles, T_base_to_S0);
    % --- 3. 如果距离小于安全阈值，产生斥力梯度 ---
    if d_min < d_safe
        % 斥力大小 (距离越近，斥力越大)
        %repulsive_force = k_obs * (d_safe - d_min);
        repulsive_force = k_obs * exp(-(d_min / d_safe));
        % --- 4. 计算距离对关节角的梯度 ∂d/∂q ---
        % 方法：数值微分或解析法
        grad_d = compute_distance_gradient(q, robot, obstacles, T_base_to_S0);
        grad_d_norm = grad_d / (norm(grad_d) + 1e-7);  % 归一化
        % --- 5. 累加到总梯度 (负号表示远离障碍物) ---
        z = z + repulsive_force * grad_d_norm;
    end
end

function grad_d = compute_distance_gradient(q, robot, obstacles,T_base_to_S0)
    % 数值微分计算 ∂d/∂q
    n_joints = length(q);
    grad_d = zeros(n_joints, 1);
    delta = 1e-4;  % 微分步长
    
        
    % 对每个关节求偏导
    for j = 1:n_joints
        q_perturbed = q;
        q_perturbed_2=q;
        q_perturbed(j) = q(j) + delta;
        q_perturbed_2(j) = q(j) - delta;
        d1 = compute_link_to_obstacle_distance(q_perturbed, robot,obstacles, T_base_to_S0);
        d2 = compute_link_to_obstacle_distance(q_perturbed_2, robot,obstacles, T_base_to_S0);

        grad_d(j) = (d1 - d2) / (2*delta);
    end
end

function d_min = compute_link_to_obstacle_distance(q, robot, obstacles, T_base_to_S0)
    % COMPUTE_LINK_TO_OBSTACLE_DISTANCE 计算所有连杆到所有障碍物的最近距离
    %
    %   输入:
    %       q            : 关节角度向量 (7×1)
    %       robot        : SerialLink 机器人对象
    %       obstacles    : 障碍物结构体数组
    %       T_base_to_S0 : 机械臂基座到全局坐标系的变换矩阵
    %
    %   输出:
    %       d_min : 全局最小距离 (标量)

    % --- 1. 获取连杆关键点坐标 ---
    link_points = get_link_points(robot, q, T_base_to_S0);
    
    % 定义 4 个连杆段 (每段对应 2 个节点)
    segments_to_check = [1, 2; 3, 4; 5, 6; 7, 8];
    num_segments = size(segments_to_check, 1);
    
    % 连杆包络半径
    link_radius = 0.05;
    safety_margin = 0.01;

    % 初始化全局最小值
    d_min = inf;

    % --- 2. 双重循环遍历：所有连杆段 vs 所有障碍物 ---
    for seg_idx = 1:num_segments
        % 获取当前连杆段的起点和终点
        start_node = segments_to_check(seg_idx, 1);
        end_node = segments_to_check(seg_idx, 2);
        
        line_start = link_points(start_node, :);
        line_end = link_points(end_node, :);
        
        % --- 3. 遍历所有障碍物 ---
        for k = 1:length(obstacles)
            obs = obstacles(k);
            d_current = inf;
            
            % --- 根据障碍物类型调用相应的距离计算函数 ---
            if strcmp(obs.type, 'cylinder')
                % 圆柱体：线段 vs 线段 (圆柱轴线)
                C = obs.params.C;
                D = obs.params.D;
                r_obs = obs.params.radius;
                
                % 计算线段到线段的最小距离
                d_line = line_min_distance(line_start, line_end, C, D);
                d_current = d_line - link_radius - r_obs - safety_margin;
                
            elseif strcmp(obs.type, 'sphere')
                % 球体：点到线段距离
                center = obs.params.center;
                r_obs = obs.params.radius;
                
                % 计算点到线段的最小距离
                d_center = point_segment_distance(center, line_start, line_end);
                d_current = d_center - link_radius - r_obs - safety_margin;
                
            elseif strcmp(obs.type, 'cuboid')
                % 长方体障碍物：正常检查所有连杆段
                vertices = obs.params.vertices;
                vertices =expand_cuboid(vertices, 0.05);
                d_cb = compute_distance_to_cuboid(line_start, line_end, vertices);
                d_current = d_cb  - safety_margin;
                
            elseif strcmp(obs.type, 'cuboid-body')
                % 身体长方体：不检查 1 号连杆段 (seg_idx==1 时跳过)
                if seg_idx == 1
                    continue;  % 跳过 1 号连杆
                else

                    vertices = obs.params.vertices;
                    vertices =expand_cuboid(vertices, 0.05);
                    d_cb = compute_distance_to_cuboid(line_start, line_end, vertices);
                    d_current = d_cb  - safety_margin;
                    
                end
            else
                % 未知类型，跳过
                continue;
            end
            
            % --- 4. 更新全局最小值 ---
            if d_current < d_min
                d_min = d_current;
            end
        end
    end
    % 
    % if d_min < 0
    %     d_min = 0;
    % end
end

function d_min = compute_distance_to_cuboid(line_start, line_end, vertices)
    % COMPUTE_DISTANCE_TO_CUBOID 计算线段到长方体的最���欧氏距离
    % 优化版：包含线到面距离、线到棱边距离、点到顶点距离的综合计算
    % 确保在所有情况下返回真实距离（包括线段完全在长方体外部的情况）
    
    A = line_start(:)';
    B = line_end(:)';
    
    % 长方体的 12 条棱边 (顶点索引对)
    edges = [
        1,2; 2,3; 3,4; 4,1;  % 底面四边
        5,6; 6,7; 7,8; 8,5;  % 顶面四边
        1,5; 2,6; 3,7; 4,8   % 连接四边
    ];
    
    % 长方体的 6 个面 (每个面 4 个顶点索引)
    faces = [
        1,2,3,4;  % 底面 (z最小)
        5,6,7,8;  % 顶面 (z最大)
        1,2,6,5;  % 前面 (y最小)
        3,4,8,7;  % 后面 (y最大)
        1,4,8,5;  % 左面 (x最小)
        2,3,7,6   % 右面 (x最大)
    ];
    
    d_min = inf;
    
    %% === 第一步：快速相交检测 ===
    % 检查线段是否与长方体某个面相交（返回0距离）
    is_intersecting = false;
    for f = 1:6
        face_vertices = vertices(faces(f, :), :);
        try
            [a, b, c, d] = plane_equation(face_vertices(1,:), face_vertices(2,:), face_vertices(3,:));
            [intersect_pt, t] = line_plane_intersection(A, B, a, b, c, d);
            if ~isempty(t) && t >= 0 && t <= 1
                if point_in_rectangle(intersect_pt, face_vertices)
                    is_intersecting = true;
                    break;
                end
            end
        catch
            % 辅助函数缺失时跳过
        end
    end
    
    if is_intersecting
        d_min = 0;
        return;
    end
    
    %% === 第二步：计算线段到 6 个面的距离 ===
    % （仅计算线段未穿过面的距离）
    for f = 1:6
        face_vertices = vertices(faces(f, :), :);
        
        % 计算平面方程
        try
            [a, b, c, d] = plane_equation(face_vertices(1,:), face_vertices(2,:), face_vertices(3,:));
            
            % 计算线段到面的距离
            d_face = line_to_face_distance(A, B, face_vertices, a, b, c, d);
            
            if d_face < d_min
                d_min = d_face;
            end
        catch
            % 如果计算出错，跳过此面
        end
    end
    
    %% === 第三步：计算线段到 12 条棱边的最短距离 ===
    for e = 1:size(edges, 1)
        idx1 = edges(e, 1);
        idx2 = edges(e, 2);
        
        edge_start = vertices(idx1, :);
        edge_end = vertices(idx2, :);
        
        % 调用线段到线段的最小距离函数
        d_edge = line_min_distance(A, B, edge_start, edge_end);
        
        if d_edge < d_min
            d_min = d_edge;
        end
    end
    
    %% === 第四步：计算线段端点到 8 个顶点的距离 ===
    for i = 1:8
        vertex = vertices(i, :);
        dist_A = norm(A - vertex);
        dist_B = norm(B - vertex);
        d_min = min([d_min, dist_A, dist_B]);
    end
    
    % 确保返回值非负（几何距离不可能为负）
    d_min = max(0, d_min);
end


%% ============ 新增辅助函数 ============

function d = line_to_face_distance(A, B, face_vertices, a, b, c, d_plane)
    % LINE_TO_FACE_DISTANCE 计算线段到平面矩形面的最短距离
    % 
    % 输入:
    %   A, B          : 线段的两个端点 (1×3 向量)
    %   face_vertices : 矩形面的 4 个顶点 (4×3 矩阵)
    %   a, b, c, d_plane : 平面方程系数 (ax + by + cz + d = 0)
    %
    % 输出:
    %   d : 线段到矩形面的最短距离
    
    % 平面法向量
    normal = [a, b, c];
    normal_norm = sqrt(a^2 + b^2 + c^2);
    
    % 计算线段两端点到平面的有符号距离
    dist_A_plane = (a*A(1) + b*A(2) + c*A(3) + d_plane) / normal_norm;
    dist_B_plane = (a*B(1) + b*B(2) + c*B(3) + d_plane) / normal_norm;
    
    % 计算线段与平面的交点参数
    denom = a*(B(1)-A(1)) + b*(B(2)-A(2)) + c*(B(3)-A(3));
    
    d_min = inf;
    
    % 情况1: 线段与平面平行或重合
    if abs(denom) < 1e-10
        % 取端点到平面距离的最小值
        d_endpoints = min(abs(dist_A_plane), abs(dist_B_plane));
        
        % 检查端点投影是否在矩形内
        proj_A = A - dist_A_plane * (normal / normal_norm);
        proj_B = B - dist_B_plane * (normal / normal_norm);
        
        if point_in_rectangle(proj_A, face_vertices)
            d_endpoints= max(0, d_endpoints);
        end
        if point_in_rectangle(proj_B, face_vertices)
            d_endpoints= max(0, d_endpoints);
        end
        
        % 如果都不在矩形内，返回到矩形边界的距离
        d_min = d_endpoints;
        
    else
        % 情况2: 线段与平面相交
        t_intersect = -dist_A_plane / denom;
        
        if t_intersect >= 0 && t_intersect <= 1
            % 交点在线段内
            intersect_pt = A + t_intersect * (B - A);
            
            % 检查交点是否在矩形内
            if point_in_rectangle(intersect_pt, face_vertices)
                d_min = 0;  % 线段穿过矩形面
                return;
            end
        end
        
        % 如果交点不在矩形内或超出线段范围，计算到矩形边界的距离
        d_min = line_to_rectangle_boundary_distance(A, B, face_vertices);
    end
    
    d = max(0, d_min);
end


function d = line_to_rectangle_boundary_distance(A, B, rect_vertices)
    % LINE_TO_RECTANGLE_BOUNDARY_DISTANCE 计算线段到矩形边界的最短距离
    %
    % 输入:
    %   A, B          : 线段的两个端点
    %   rect_vertices : 矩形的 4 个顶点 (4×3 矩阵)
    %
    % 输出:
    %   d : 线段到矩形边界的最短距离
    
    d = inf;
    
    % 矩形的 4 条边
    rect_edges = [
        1, 2; 2, 3; 3, 4; 4, 1
    ];
    
    % 计算线段到矩形各边的距离
    for i = 1:4
        v1_idx = rect_edges(i, 1);
        v2_idx = rect_edges(i, 2);
        
        edge_start = rect_vertices(v1_idx, :);
        edge_end = rect_vertices(v2_idx, :);
        
        % 计算线段��这条边的最短距离
        d_edge = line_min_distance(A, B, edge_start, edge_end);
        d = min(d, d_edge);
    end
    
    % 计算线段端点到矩形顶点的距离
    for i = 1:4
        vertex = rect_vertices(i, :);
        d = min(d, norm(A - vertex));
        d = min(d, norm(B - vertex));
    end
end

%% 计算位姿误差
function delta_x = compute_pose_error(T_current, T_target)
    % 提取位置误差
    if isobject(T_current) || isstruct(T_current)
        % 如果是对象或结构体，使用transl函数可能返回不同格式
        p_current = T_current.t;  % 直接获取平移向量
    else
        % 如果是矩阵
        p_current = T_current(1:3, 4);
    end
    
    if isobject(T_target) || isstruct(T_target)
        p_target = T_target.t;
    else
        p_target = T_target(1:3, 4);
    end
    
    % 确保p_current和p_target是3x1列向量
    p_current = p_current(:);
    p_target = p_target(:);
    
    % 计算位置误差
    dp = p_target - p_current;  % 3×1列向量
    
    % 提取旋转矩阵
    if isobject(T_current) || isstruct(T_current)
        % 如果T_current是对象或结构体，使用.R属性
        R_current = T_current.R;
    else
        % 否则从矩阵中提取
        R_current = T_current(1:3, 1:3);
    end
    
    if isobject(T_target) || isstruct(T_target)
        R_target = T_target.R;
    else
        R_target = T_target(1:3, 1:3);
    end
    
    % 计算旋转误差
    dR = R_target * R_current';
    %dR = R_current'* R_target  ;
    
    % 将旋转误差转换为角速度形式
    [w_angle, w_axis] = tr2angvec(dR);
    w_axis = w_axis(:);  % 确保是列向量
    dw = w_axis * w_angle;  % 3×1列向量
    
    % 组合位姿误差
    delta_x = [dp; dw];  % 6×1列向量
    
end

%% 辅助函数：计算伪逆
function J_pinv = compute_pseudoinverse(J)
    % 使用SVD计算伪逆，提高数值稳定性
    [U, S, V] = svd(J);
    
    % 处理奇异值
    tol = max(size(J)) * eps(max(diag(S)));
    r = sum(diag(S) > tol);
    
    if r < size(S, 1)
        % 如果存在很小的奇异值，进行处理
        S_inv = zeros(size(S'));
        for i = 1:r
            S_inv(i, i) = 1/S(i, i);
        end
        J_pinv = V * S_inv * U';
    else
        % 标准伪逆
        J_pinv = V * pinv(S) * U';
    end
end

%% 生成随机构型
function q = generate_random_config(robot)
    q = zeros(1, 7);
    for i = 1:7
        limits = robot.links(i).qlim;
        q(i) = limits(1) + (limits(2) - limits(1)) * rand();
        q(i) =q(i) *0.3;
    end
end
function q = generate_random(robot)
    q = zeros(1, 7);
    for i = 1:7
        limits = robot.links(i).qlim;
        q(i) = limits(1) + (limits(2) - limits(1)) * rand();
        q(i) =q(i) ;
    end
end
%% ------------------------------------------------------------------------
%% 核心功能函数库
%% ------------------------------------------------------------------------

function T = dh_matrix(a, alpha, d, theta)
    % DH_MATRIX 计算改进型 DH (Modified DH) 变换矩阵
    %   T = dh_matrix(a, alpha, d, theta) 返回 4x4 的齐次变换矩阵。
    %
    %   输入:
    %       a     : 连杆长度
    %       alpha : 连杆扭转角
    %       d     : 连杆偏距
    %       theta : 关节角
    %
    %   输出:
    %       T     : 4x4 变换矩阵
    
    T = [cos(theta),            -sin(theta),             0,            a;
         cos(alpha)*sin(theta),  cos(alpha)*cos(theta),   -sin(alpha), -d*sin(alpha);
         sin(alpha)*sin(theta),  sin(alpha)*cos(theta),   cos(alpha),   d*cos(alpha);
         0,                      0,                       0,            1];
end

function [lefth,righth]=draw_human_body(q_left,q_right)
    % DRAW_HUMAN_BODY 绘制固定的人体躯干模型（长方体）
    
    % 1. 定义身体（躯干）的本地坐标（以S0为基座的相对坐标）
    body_width = 0.135;  % X方向宽度
    body_depth = 0.28;  % Y方向厚度
    body_height = -0.39454; % Z方向高度
    body_x0 = -body_width/2;
    body_y0 = -body_depth/2;
    body_z0 = 0.0615;
    body_vertices = generate_cuboid_vertices(body_x0, body_y0, body_z0, body_width, body_depth, body_height);%绘制身体
    draw_cuboid_with_faces(body_vertices, [0.5, 0.5, 0.5], 0.7);
    % 绘制基座
    % plot3([0 0], [0.14   0.25+0.1299], [0 0], 'k', 'LineWidth', 3);
    % plot3([0 0], [-0.14 -0.25-0.1299], [0 0], 'k', 'LineWidth', 3);
    % 1. 定义变换参数
    T_S0_to_R0 = dh_matrix(0, -pi/2, 0.0698, -pi/2);  % S0->R0变换
    T_S0_to_L0 = dh_matrix(0, pi/2, 0.0698, pi/2);    % S0->L0变换
    
    % 2. 创建机械臂对象
    right_arm = create_human_robot('right');
    left_arm = create_human_robot('left');
    
    % 3. 定义关节角度
    % q_right = [0, pi/2, 0, pi/2, 0, -pi/2, 0];  % 右臂默认姿态
    % q_left = [0, 0, 0, 0, 0, 0, 0];             % 左臂目标姿态
    right_pts = get_link_points(right_arm, q_right, T_S0_to_R0);
    left_pts = get_link_points(left_arm, q_left, T_S0_to_L0);
    righth=plot_arm_structure_fixed(right_pts, 'b', 'Right');
    lefth=plot_arm_structure_fixed(left_pts, 'b', 'Left');
end
function setup_plot_environment(title_str)
    % SETUP_PLOT_ENVIRONMENT 初始化 3D 绘图环境
    figure('Position', [100, 100, 1200, 800], 'Color', 'white');
    hold on; grid on; axis equal;
    
    xlabel('X (m)', 'FontSize', 12, 'FontWeight', 'bold');
    ylabel('Y (m)', 'FontSize', 12, 'FontWeight', 'bold');
    zlabel('Z (m)', 'FontSize', 12, 'FontWeight', 'bold');
    title(title_str, 'FontSize', 14, 'FontWeight', 'bold');
    
    view(135, 30);
    rotate3d on;
    xlim([-1.0, 1.0]);
    ylim([-1.0, 1.0]);
    zlim([-1.5, 1.0]);
end
function exp_vertices = expand_cuboid(vertices, r)
    % EXPAND_CUBOID 向外扩展长方体顶点（基于指定半径）
    %
    %   输入:
    %       vertices   : 8x3 原始长方体顶点坐标矩阵（每行对应一个顶点的[x,y,z]）
    %       r          : 标量，长方体向外扩展的半径（单位：m，正数表示向外扩展）
    %   输出:
    %       exp_vertices: 8x3 扩展后的长方体顶点坐标矩阵
    % 计算原始长方体的边界
    x_min = min(vertices(:,1)); x_max = max(vertices(:,1));
    y_min = min(vertices(:,2)); y_max = max(vertices(:,2));
    z_min = min(vertices(:,3)); z_max = max(vertices(:,3));
    
    % 生成扩展后的长方体顶点（扩展后长度=原长度+2r）
    exp_vertices = generate_cuboid_vertices(x_min-r, y_min-r, z_min-r,...
        (x_max-x_min)+2*r, (y_max-y_min)+2*r, (z_max-z_min)+2*r);
end
function robot = create_human_robot(side)
    % CREATE_HUMAN_ROBOT 创建左右机械臂的 SerialLink 对象
    %
    %   输入:
    %       side : 字符串，'right' 或 'left'
    %
    %   输出:
    %       robot : Robotics Toolbox 的 SerialLink 对象
    torso_height = 0.13665; % 躯干高度 (本地基座偏移)
    d2 = 0.21095;    % 肩部到肘部的距离
    d4 = 0.18105;    % 肘部到腕部的距离
    d6 = 0.12555;    % 腕部到末端的距离
    
    
    %L = Link.empty(7);
    
    if strcmp(side, 'right')
        % 右臂 DH 参数 (Modified)
        L(1) = Link('revolute', 'd', torso_height, 'a', 0, 'alpha', 0, 'offset', 0, 'modified');
        L(2) = Link('revolute', 'd', 0, 'a', 0, 'alpha', -pi/2, 'offset', -pi/2, 'modified');
        L(3) = Link('revolute', 'd', d2, 'a', 0, 'alpha', pi/2, 'offset', pi/2, 'modified');
        L(4) = Link('revolute', 'd', 0, 'a', 0, 'alpha', pi/2, 'offset', 0, 'modified');
        L(5) = Link('revolute', 'd', d4, 'a', 0, 'alpha', -pi/2, 'offset', 0, 'modified');
        L(6) = Link('revolute', 'd', 0, 'a', 0, 'alpha', pi/2, 'offset', 0, 'modified');
        L(7) = Link('revolute', 'd', d6, 'a', 0, 'alpha', -pi/2, 'offset', 0, 'modified');
        limit_J1 = [-180, 180] * pi/180;
        limit_J2 = [-20,  220] * pi/180;
        limit_J3 = [-180, 180] * pi/180; 
        limit_J4 = [-150, 150] * pi/180; 
        limit_J5 = [-180, 180] * pi/180;
        limit_J6 = [-160, 160] * pi/180;
        limit_J7 = [-180, 180] * pi/180;
    elseif strcmp(side, 'left')
        % 左臂 DH 参数 (镜像对称)
        L(1) = Link('revolute', 'd', torso_height, 'a', 0, 'alpha', 0, 'offset', 0, 'modified');
        L(2) = Link('revolute', 'd', 0, 'a', 0, 'alpha', pi/2, 'offset', pi/2, 'modified');
        L(3) = Link('revolute', 'd', d2, 'a', 0, 'alpha', -pi/2, 'offset', -pi/2, 'modified');
        L(4) = Link('revolute', 'd', 0, 'a', 0, 'alpha', -pi/2, 'offset', 0, 'modified');
        L(5) = Link('revolute', 'd', d4, 'a', 0, 'alpha', pi/2, 'offset', 0, 'modified');
        L(6) = Link('revolute', 'd', 0, 'a', 0, 'alpha', -pi/2, 'offset', 0, 'modified');
        L(7) = Link('revolute', 'd', d6, 'a', 0, 'alpha', pi/2, 'offset', 0, 'modified');
        limit_J1 = [-180, 180] * pi/180;
        limit_J2 = [-220,  20] * pi/180;
        limit_J3 = [-180, 180] * pi/180; 
        limit_J4 = [-150, 150] * pi/180; 
        limit_J5 = [-180, 180] * pi/180;
        limit_J6 = [-160, 160] * pi/180;
        limit_J7 = [-180, 180] * pi/180;
    else
        error('无效的机械臂侧边标识，必须为 ''right'' 或 ''left''');
    end
    
    % 设置关节限位
       % 定义通用限位 (可根据实际硬件微调)

    
    limits_matrix = [
        limit_J1;
        limit_J2;
        limit_J3;
        limit_J4;
        limit_J5;
        limit_J6;
        limit_J7
    ];
    
    for i = 1:7
        L(i).qlim = limits_matrix(i, :);
    end
    % 设置本地基座偏移 (躯干高度)
    base_offset = [1, 0, 0, 0;
                   0, 1, 0, 0;
                   0, 0, 1, 0;  
                   0, 0, 0, 1];
    
    robot = SerialLink(L, 'name', [upper(side) '_ARM']);
    robot.base = base_offset;
end

function link_points = get_link_points(robot, q, T_base_to_S0)
    % GET_LINK_POINTS 计算机械臂连杆节点在全局坐标系 S0 中的位置
    %
    %   输入:
    %       robot       : SerialLink 对象
    %       q           : 关节角度向量 (1x7 或 7x1)
    %       T_base_to_S0: 从机械臂基座 (R0/L0) 到全局坐标系 (S0) 的变换矩阵
    %
    %   输出:
    %       link_points : 8x3 矩阵，每行是一个节点的 (x,y,z) 坐标
    
    if isrow(q)
        q = q';
    end
    
    link_points = zeros(8, 3);
    
    % 获取机器人本地基座变换
    local_base = robot.base;
    if isa(local_base, 'SE3')
        T_local = local_base.T;
    else
        T_local = local_base;
    end
    
    % 计算全局基座变换：T_global = T_base_to_S0 * T_local
    T_current = T_base_to_S0 * T_local;
    
    link_points(1, :) = T_current(1:3, 4)';
    
    % 正向运动学迭代计算各连杆末端位置
    for i = 1:7
        T_i = robot.links(i).A(q(i));
        if isa(T_i, 'SE3')
            T_i_matrix = T_i.T;
        else
            T_i_matrix = T_i;
        end
        
        T_current = T_current * T_i_matrix;
        link_points(i+1, :) = T_current(1:3, 4)';
    end
end

function R = rotation_matrix(axis, angle)
    % 绕任意轴旋转的罗德里格斯旋转公式
    axis = axis / norm(axis);
    ux = axis(1); uy = axis(2); uz = axis(3);
    c = cos(angle); s = sin(angle); C = 1-c;
    
    R = [ux*ux*C + c,    ux*uy*C - uz*s, ux*uz*C + uy*s;
         uy*ux*C + uz*s, uy*uy*C + c,    uy*uz*C - ux*s;
         uz*ux*C - uy*s, uz*uy*C + ux*s, uz*uz*C + c];
end

function d = line_min_distance(a0, a1, b0, b1)
    u = a1 - a0;
    v = b1 - b0;
    w = a0 - b0;
    
    a = dot(u, u);
    b = dot(u, v);
    c = dot(v, v);
    d_param = dot(u, w);
    e = dot(v, w);
    
    SMALL_NUM = 1e-12;
    
    % 处理退化情况
    if a <= SMALL_NUM && c <= SMALL_NUM
        d = norm(a0 - b0);
        return;
    end
    
    if a <= SMALL_NUM
        d = point_segment_distance(a0, b0, b1);
        return;
    end
    
    if c <= SMALL_NUM
        d = point_segment_distance(b0, a0, a1);
        return;
    end
    
    % 无约束解
    denom = a*c - b*b;
    if abs(denom) > SMALL_NUM
        t = (b*e - c*d_param) / denom;
        s = (a*e - b*d_param) / denom;
        
        if t >= 0 && t <= 1 && s >= 0 && s <= 1
            pA = a0 + t * u;
            pB = b0 + s * v;
            d = norm(pA - pB);
            return;
        end
    end
    
    % 比较端点距离
    d1 = point_segment_distance(a0, b0, b1);
    d2 = point_segment_distance(a1, b0, b1);
    d3 = point_segment_distance(b0, a0, a1);
    d4 = point_segment_distance(b1, a0, a1);
    
    d = min([d1, d2, d3, d4]);
end

function dist = point_segment_distance(p, s0, s1)
    v = s1 - s0;
    vv = dot(v, v);
    
    if vv <= 1e-12
        dist = norm(p - s0);
        return;
    end
    
    t = dot(p - s0, v) / vv;
    t = max(0, min(1, t));
    proj = s0 + t * v;
    dist = norm(p - proj);
end

function flag = point_in_rectangle(pt, rect_vertices)
    % rect_vertices：平面矩形的4个顶点
    % 投影到x-y平面（根据平面法向量自动适配）
    normal = cross(rect_vertices(2,:)-rect_vertices(1,:), rect_vertices(3,:)-rect_vertices(1,:));
    normal = abs(normal);
    [~, axis] = max(normal);  % 确定垂直于平面的轴
    proj_axis = [1,2,3] ~= axis;  % 投影轴
    
    % 点和矩形顶点的投影
    pt_proj = pt(proj_axis);
    rect_proj = rect_vertices(:, proj_axis);
    
    % 判断投影点是否在矩形投影内
    x_min = min(rect_proj(:,1)); x_max = max(rect_proj(:,1));
    y_min = min(rect_proj(:,2)); y_max = max(rect_proj(:,2));
    flag = (pt_proj(1) >= x_min - 1e-6) && (pt_proj(1) <= x_max + 1e-6) && ...
           (pt_proj(2) >= y_min - 1e-6) && (pt_proj(2) <= y_max + 1e-6);
end

function [a, b, c, d] = plane_equation(p1, p2, p3)
%a,b,c为平面法向量 d = -n·P1
    v1 = p2 - p1; v2 = p3 - p1;
    a = v1(2)*v2(3) - v1(3)*v2(2);
    b = v1(3)*v2(1) - v1(1)*v2(3);
    c = v1(1)*v2(2) - v1(2)*v2(1);
    d = -(a*p1(1) + b*p1(2) + c*p1(3));
end

function [intersect_pt, t] = line_plane_intersection(A, B, a, b, c, d)
%直线与平面的交点
    vec_AB = B - A;
    denominator = a*vec_AB(1) + b*vec_AB(2) + c*vec_AB(3);
    if abs(denominator) < 1e-6
        intersect_pt = []; t = []; return;
    end
    t = -(a*A(1) + b*A(2) + c*A(3) + d) / denominator;
    intersect_pt = A + t*vec_AB;
end
%% ------------------------------------------------------------------------
%% 碰撞检测与可视化函数库
%% ------------------------------------------------------------------------
function vertices = generate_cuboid_vertices(x0, y0, z0, Lx, Ly, Lz)
    % 生成长方体的8个顶点坐标
    vertices = [
        x0, y0, z0;           % 顶点1 - 近左下
        x0+Lx, y0, z0;        % 顶点2 - 近右下
        x0+Lx, y0+Ly, z0;     % 顶点3 - 远右下
        x0, y0+Ly, z0;        % 顶点4 - 远左下
        x0, y0, z0+Lz;        % 顶点5 - 近左上
        x0+Lx, y0, z0+Lz;     % 顶点6 - 近右上
        x0+Lx, y0+Ly, z0+Lz;  % 顶点7 - 远右上
        x0, y0+Ly, z0+Lz      % 顶点8 - 远左上
    ];
end
function draw_obstacle_cylinder(C, D, radius, color, alpha)
    % DRAW_OBSTACLE_CYLINDER 绘制圆柱形障碍物（彻底修复维度不兼容）
    %
    %   输入:
    %       C      : 1x3 圆柱中心线起点 [x, y, z]
    %       D      : 1x3 圆柱中心线终点 [x, y, z]
    %       radius : 圆柱半径
    %       color  : 颜色 [r, g, b] 或字符
    %       alpha  : 透明度 (0-1)

    if nargin < 5, alpha = 0.6; end
    if nargin < 4, color = [0.8, 0.3, 0.3]; end % 默认红色
    
    % 绘制圆柱体中心线
    plot3([C(1), D(1)], [C(2), D(2)], [C(3), D(3)], ...
          'r-', 'LineWidth', 6, 'Color', [0.8, 0, 0], 'HandleVisibility', 'off');
    
    % 圆柱体核心参数计算
    vec_CD = D - C;                % 中心线向量
    height = norm(vec_CD);         % 圆柱高度
    if height < 1e-6, return; end  % 避免零长度圆柱
    direction = vec_CD / height;   % 中心线单位方向向量
    center = (C + D) / 2;          % 圆柱中心点

    % 生成基础圆柱（Z轴方向，高度1，中心在Z=0.5）
    [X, Y, Z] = cylinder(radius, 30);  % 30边形高分辨率
    Z = Z - 0.5;                      % 将圆柱中心移到Z=0
    Z = Z * height;                   % 缩放到实际高度

    % 旋转圆柱到目标方向
    if norm(direction - [0, 0, 1]) > 1e-6
        % 计算从Z轴到目标方向的旋转矩阵
        z_axis = [0, 0, 1];
        rot_axis = cross(z_axis, direction);
        rot_angle = acos(dot(z_axis, direction));
        R = rotation_matrix(rot_axis, rot_angle);  % 调用已有旋转矩阵函数

        % 旋转所有顶点（向量化操作）
        %num_points = numel(X);
        points = [reshape(X, [], 1), reshape(Y, [], 1), reshape(Z, [], 1)]';
        rotated_points = R * points;  % 先旋转

        % 赋值回矩阵并平移到中心点
        X = reshape(rotated_points(1, :) + center(1), size(X));
        Y = reshape(rotated_points(2, :) + center(2), size(Y));
        Z = reshape(rotated_points(3, :) + center(3), size(Z));
    else
        % 无需旋转，直接平移到中心点
        X = X + center(1);
        Y = Y + center(2);
        Z = Z + center(3);
    end

    % 绘制圆柱体表面
    surf(X, Y, Z, ...
         'FaceColor', color, ...
         'FaceAlpha', alpha, ...
         'EdgeColor', 'none', ...
         'FaceLighting', 'gouraud', ...
         'HandleVisibility', 'off');

    % 绘制端面（核心修复：维度匹配）
    % 生成垂直于中心线的两个正交向量（3x1 列向量）
    [u, v] = orthogonal_vectors(direction);
    %size(v)
    theta = linspace(0, 2*pi, 30);  % 1x30 角度向量
    cos_theta = cos(theta);         % 1x30
    sin_theta = sin(theta);         % 1x30
    %size(sin_theta)
    % 关键修复：矩阵乘法生成 3x30 的圆顶点矩阵
    % u(3x1) * cos_theta(1x30) = 3x30; v(3x1) * sin_theta(1x30) = 3x30

    circle_matrix = radius * (u * cos_theta + v * sin_theta);  % 3x30
    
    % C(1x3) 与 circle_matrix(3x30) 广播相加，转置为 30x3 适配 patch 输入
    circle_C = (C + circle_matrix')';  % 3x30（行：x/y/z，列：顶点）
    circle_D = (D + circle_matrix')';  % 3x30
    
    % 绘制起点端面（patch 需 Nx3 顶点矩阵，转置为 30x3）
    patch(circle_C(1, :), circle_C(2, :), circle_C(3, :), color, ...
          'FaceAlpha', 0.4, ...
          'EdgeColor', color, ...
          'LineWidth', 1.5, ...
          'HandleVisibility', 'off');
    % 绘制终点端面
    patch(circle_D(1, :), circle_D(2, :), circle_D(3, :), color, ...
          'FaceAlpha', 0.4, ...
          'EdgeColor', color, ...
          'LineWidth', 1.5, ...
          'HandleVisibility', 'off');
end

% 辅助函数：生成垂直于指定向量的两个正交向量（返回 3x1 列向量）
function [u, v] = orthogonal_vectors(n)
    n = n / norm(n);  % 确保是单位向量
    if abs(n(1)) > abs(n(2))
        u = [n(3); 0; -n(1)];  % 3x1 列向量（核心调整）
    else
        u = [0; -n(3); n(2)];
    end
    u = u / norm(u);           % 单位化
    v = cross(n, u);           % 3x1 列向量（与n和u正交）
    v = v / norm(v);
    v=v';
end
function draw_cuboid_with_faces(vertices, color, alpha)
    % DRAW_CUBOID_WITH_FACES 绘制长方体障碍物
    %
    %   输入:
    %       vertices : 8x3 顶点坐标矩阵
    %       color    : 颜色 [r, g, b] 或字符
    %       alpha    : 透明度 (0-1)
    
    if nargin < 3, alpha = 0.4; end
    if nargin < 2, color = [0.8, 0.3, 0.3]; end % 默认红色
    
    faces = {
        [1,2,3,4];  % 底面
        [5,6,7,8];  % 顶面
        [1,2,6,5];  % 前面
        [3,4,8,7];  % 后面
        [1,4,8,5];  % 左面
        [2,3,7,6]   % 右面
    };
    
    for i = 1:length(faces)
        patch('Vertices', vertices, 'Faces', faces{i}, ...
              'FaceColor', color, 'FaceAlpha', alpha, ...
              'EdgeColor', 'k', 'LineWidth', 1, ...
              'FaceLighting', 'gouraud', 'EdgeLighting', 'flat', ...
              'HandleVisibility', 'off');
    end
end
function draw_obstacle_sphere(center, radius, color, alpha)
    % DRAW_OBSTACLE_SPHERE 绘制球形障碍物
    %
    %   输入:
    %       center : 1x3 球心坐标 [x, y, z]
    %       radius : 球体半径
    %       color  : 颜色 [r, g, b] 或字符
    %       alpha  : 透明度 (0-1)

    if nargin < 4, alpha = 0.5; end
    if nargin < 3, color = [0.3, 0.3, 0.8]; end % 默认蓝色

    % 生成球面网格
    [x, y, z] = sphere(30); % 30x30 的网格点
    x = x * radius + center(1);
    y = y * radius + center(2);
    z = z * radius + center(3);

    % 绘制球体表面
    surf(x, y, z, ...
         'FaceColor', color, ...
         'FaceAlpha', alpha, ...
         'EdgeColor', 'none', ...
         'HandleVisibility', 'off');
end
function [collision_flag, collision_link] = collision_detect_cylinder(robot, q, obstacle, T_base_to_S0)
    % COLLISION_DETECT_CYLINDER 圆柱形障碍物碰撞检测
    %
    %   输入:
    %       robot         : SerialLink 对象
    %       q             : 关节角度向量 (1x7 或 7x1)
    %       obstacle      : 结构体，包含障碍物类型和参数，如 obstacle.type='cylinder', obstacle.params.C, obstacle.params.D, obstacle.params.radius
    %       T_base_to_S0  : 机械臂基座到全局坐标系的变换矩阵
    %   输出:
    %       collision_flag: 逻辑值，是否碰撞
    %       collision_link: 碰撞的连杆索引列表

    C = obstacle.params.C;
    D = obstacle.params.D;
    r_obstacle = obstacle.params.radius;

    collision_flag = false;
    collision_link = [];

    % 各连杆包络圆柱体半径
    link_radius = [0.05, 0.05, 0.05, 0.05];

    % 安全裕度
    safety_margin = 0.01;

    % 获取连杆端点坐标
    link_points = get_link_points(robot, q, T_base_to_S0);
    segments_to_check = [
        1, 2;   %'Base';       基座段 (连杆 1-2)
        3, 4;   %'UpperArm';  大臂段 (连杆 3-4)
        5, 6;   %'Forearm';    小臂段 (连杆 5-6)
        7, 8;   %'Hand'        手掌段 (连杆 6-7) - 如需检查末端执行器，可改为 7, 8, 'EndEffector'
    ];
     for seg_idx = 1:size(segments_to_check, 1)
            start_node = segments_to_check(seg_idx, 1);
            end_node = segments_to_check(seg_idx, 2);
            %segment_name = segments_to_check(seg_idx, 3);
            link_radius_val = link_radius(seg_idx);

            line1_start = link_points(start_node, :);
            line1_end = link_points(end_node, :);
            % 计算直线间最小距离
            dis = line_min_distance(line1_start, line1_end, C, D); % 使用结构体内的参数

            % 判断是否碰撞
            if dis <= link_radius_val + r_obstacle + safety_margin
                collision_flag = true;
                collision_link = [collision_link, seg_idx];
            end
     end
end

function [collision_flag, collision_link] = collision_detect_cuboid(robot, q, obstacle, T_base_to_S0, Isbody)
    % COLLISION_DETECT_CUBOID 长方体障碍物碰撞检测
    %
    %   输入:
    %       robot           : SerialLink 对象
    %       q               : 关节角度向量 (1x7 或 7x1)
    %       obstacle        : 结构体，包含障碍物类型和参数，如 obstacle.type='cuboid', obstacle.params.vertices
    %       T_base_to_S0    : 机械臂基座到全局坐标系的变换矩阵
    %   输出:
    %       collision_flag  : 逻辑值，是否碰撞
    %       collision_link  : 碰撞的连杆索引列表

    obs_vertices = obstacle.params.vertices; % 使用结构体内的参数
    exp_obs_vertices = expand_cuboid(obs_vertices,0.05);
    collision_flag = false;
    collision_link = [];
    link_points = get_link_points(robot, q, T_base_to_S0);
    if Isbody
        segments_to_check = [
       %1, 2;   % 基座段 (连杆1)
        3, 4;   % 大臂段 (连杆2)
        5, 6;   % 小臂段 (连杆3)
        7, 8];  % 手掌段 (连杆4)
    else
        segments_to_check = [
        1, 2;   % 基座段 (连杆1)
        3, 4;   % 大臂段 (连杆2)
        5, 6;   % 小臂段 (连杆3)
        7, 8];  % 手掌段 (连杆4)
    end
    % 定义扩展障碍物的6个平面（每个平面4个顶点）
    obs_faces = [
        1,2,3,4;   % 底面（z最小）
        5,6,7,8;   % 顶面（z最大）
        1,2,6,5;   % 前面（y最小）
        3,4,8,7;   % 后面（y最大）
        1,4,8,5;   % 左面（x最小）
        2,3,7,6    % 右面（x最大）
    ];
    
    for seg_idx = 1:size(segments_to_check, 1)
        % 获取当前连杆的起止点（与圆柱碰撞检测对齐）
        start_node = segments_to_check(seg_idx, 1);
        end_node = segments_to_check(seg_idx, 2);
        
        
        A = link_points(start_node, :);  % 连杆起点
        B = link_points(end_node, :);    % 连杆终点
        link_collision = false;
        
        % 遍历障碍物的6个平面
        for f = 1:6
            % 获取平面的4个顶点
            face_vertices = exp_obs_vertices(obs_faces(f,:), :);
            % 计算平面方程
            [a, b, c, d] = plane_equation(face_vertices(1,:), face_vertices(2,:), face_vertices(3,:));
            % 计算直线与平面交点
            [pt, t] = line_plane_intersection(A, B, a, b, c, d);
            % 判断交点是否有效
            if ~isempty(pt) && t >= 0 && t <= 1
                % 判断交点是否在平面矩形内
                if point_in_rectangle(pt, face_vertices)
                    link_collision = true;
                    break;
                end
            end
        end
        
        if link_collision
            collision_flag = true;
            if Isbody
                collision_link = [collision_link, seg_idx+1];
            else
                collision_link = [collision_link, seg_idx];
            end
            
        end
    end
end
function [collision_flag, collision_link] = collision_detect_sphere(robot, q, obstacle, T_base_to_S0)
    % COLLISION_DETECT_SPHERE 球形障碍物碰撞检测
    %
    %   输入:
    %       robot         : SerialLink 对象
    %       q             : 关节角度向量 (1x7 或 7x1)
    %       obstacle      : 结构体，包含障碍物参数，如 obstacle.params.center, obstacle.params.radius
    %       T_base_to_S0  : 机械臂基座到全局坐标系的变换矩阵
    %   输出:
    %       collision_flag: 逻辑值，是否碰撞
    %       collision_link: 碰撞的连杆索引列表 (对于球体，通常是所有链路中最近的一个)

    center = obstacle.params.center;
    r_obstacle = obstacle.params.radius;

    collision_flag = false;
    collision_link = [];

    link_radius = [0.05, 0.05, 0.05, 0.05]; % 连杆包络半径
    safety_margin = 0.01; % 安全裕度

    link_points = get_link_points(robot, q, T_base_to_S0);

    % 检查所有连杆段与球体的距离
    for seg_idx = 1:4 % 对应4个主要连杆段 (1-2, 3-4, 5-6, 7-8)
        start_node = 2*seg_idx-1;
        end_node = 2*seg_idx;

        line_start = link_points(start_node, :);
        line_end = link_points(end_node, :);

        % 计算线段到球心的最短距离
        dist_to_center = point_segment_distance(center, line_start, line_end);

        % 检查是否碰撞
        if dist_to_center <= link_radius(seg_idx) + r_obstacle + safety_margin
            collision_flag = true;
            collision_link = [collision_link, seg_idx]; % 记录碰撞的连杆索引
        end
    end
end
function [collision_flag, collision_link, obstacle_idx] = collision_detect_unified(robot, q, obstacles, T_base_to_S0)
    % COLLISION_DETECT_UNIFIED 统一碰撞检测入口
    %
    %   输入:
    %       robot         : SerialLink 对象
    %       q             : 关节角度向量 (1x7 或 7x1)
    %       obstacles     : 障碍物结构体数组
    %       T_base_to_S0  : 机械臂基座到全局坐标系的变换矩阵
    %   输出:
    %       collision_flag: 逻辑值，是否与任一障碍物碰撞
    %       collision_link: 碰撞的连杆索引列表 (汇总所有障碍物的碰撞结果)
    %       obstacle_idx  : 碰撞的障碍物在 obstacles 数组中的索引列表

    collision_flag = false;
    collision_link = [];
    obstacle_idx = [];

    for i = 1:length(obstacles)
        obs = obstacles(i);
        if strcmp(obs.type, 'cylinder')
            [col_flag, col_links] = collision_detect_cylinder(robot, q, obs, T_base_to_S0);
        elseif strcmp(obs.type, 'cuboid-body')
            [col_flag, col_links] = collision_detect_cuboid(robot, q, obs, T_base_to_S0,true);
        elseif strcmp(obs.type, 'cuboid')
            [col_flag, col_links] = collision_detect_cuboid(robot, q, obs, T_base_to_S0,false);
        elseif strcmp(obs.type, 'sphere') 
            [col_flag, col_links] = collision_detect_sphere(robot, q, obs, T_base_to_S0);
        else
            warning('未知障碍物类型: %s, 跳过检测。', obs.type);
            continue; % 跳过未知类型
        end

        if col_flag
            collision_flag = true;
            collision_link = [collision_link, col_links];
            obstacle_idx = [obstacle_idx, i];
        end
    end

    % 去除重复的连杆索引
    if ~isempty(collision_link)
        collision_link = unique(collision_link);
    end
    if ~isempty(obstacle_idx)
        obstacle_idx = unique(obstacle_idx);
    end
end
% 配套：返回绘制句柄的机械臂绘制函数
function plot_handles = plot_arm_structure_fixed(link_points, color_spec, label_prefix)
    plot_handles = [];
    hold on;
    
    % 绘制连杆（返回句柄）
    h_link = plot3(link_points(:,1), link_points(:,2), link_points(:,3), ...
          [color_spec '-'], 'LineWidth', 5, 'Marker', 'none', 'DisplayName', [label_prefix ' Arm']);
    plot_handles = [plot_handles, h_link];
    
    % 绘制关节（返回句柄）
    num_points = size(link_points, 1);
    for i = 1:num_points
        if i == 1
            ms = 12; lw = 2; fc = 'k'; 
        elseif i <= 4
            ms = 10; lw = 1.5; fc = color_spec;
        else
            ms = 8; lw = 1; fc = color_spec; 
        end
        h_joint = plot3(link_points(i,1), link_points(i,2), link_points(i,3), ...
              [color_spec 'o'], 'MarkerSize', ms, 'MarkerFaceColor', fc, 'LineWidth', lw, ...
              'HandleVisibility', 'off');
        plot_handles = [plot_handles, h_joint];
    end
    
    % 绘制末端执行器（返回句柄）
    h_end = plot3(link_points(end,1), link_points(end,2), link_points(end,3), ...
          [color_spec 's'], 'MarkerSize', 14, 'MarkerFaceColor', 'y', 'LineWidth', 2, ...
          'HandleVisibility', 'off');
    plot_handles = [plot_handles, h_end];
end
function visualize_collisions(collision_flag, link_points, collision_link)
    % VISUALIZE_COLLISIONS 在3D图中高亮显示发生碰撞的连杆
    %
    %   输入:
    %       collision_flag  : 逻辑值，是否发生碰撞
    %       link_points     : Nx3 矩阵，包含所有连杆节点的 (x,y,z) 坐标
    %       collision_link  : 向量，包含发生碰撞的连杆索引 (1-based, 对应 link_points 的行号)
    %
    %   功能:
    %       如果 collision_flag 为 true 且 collision_link 非空，
    %       则在当前图形窗口中用红色粗线绘制碰撞的连杆段。

    % 检查是否需要绘制
    if ~collision_flag || isempty(collision_link)
        return; % 没有碰撞或无有效数据，直接返回
    end
    segments_to_check = [
        1, 2;   %'Base';       基座段 (连杆 1-2)
        3, 4;   %'UpperArm';  大臂段 (连杆 3-4)
        5, 6;   %'Forearm';    小臂段 (连杆 5-6)
        7, 8;   %'Hand'        手掌段 (连杆 6-7) - 如需检查末端执行器，可改为 7, 8, 'EndEffector'
    ];
    for seg_idx = 1:length(collision_link)
            idx =collision_link(seg_idx);
            
            start_node = segments_to_check(idx, 1);
            end_node = segments_to_check(idx, 2);
            line1_start = link_points(start_node, :);
            line1_end = link_points(end_node, :);
            % 绘制红色加粗线段
            plot3(...
                [line1_start(1), line1_end(1)], ...
                [line1_start(2), line1_end(2)], ...
                [line1_start(3), line1_end(3)], ...
                'r-', 'LineWidth', 8, 'HandleVisibility', 'off');
    end
    % 强制刷新图形以立即显示
    drawnow;
    fprintf('检测到碰撞！碰撞连杆: %s\n' ,mat2str(collision_link));
end
function body_vertices = human_body_vertices()
    % DRAW_HUMAN_BODY_WITH_VERTICES 绘制人体躯干并返回顶点矩阵
    body_width = 0.135;  % X方向宽度
    body_depth = 0.28;  % Y方向厚度
    body_height = -0.39454; % Z方向高度
    body_x0 = -body_width/2;
    body_y0 = -body_depth/2;
    body_z0 = 0.0615;
    %r=0.05;
    % 生成躯干顶点
    body_vertices = generate_cuboid_vertices(body_x0, body_y0, body_z0, body_width, body_depth, body_height);
    %exp_vertices = expand_cuboid(body_vertices, r);
end


%% --- 辅助函数 ---

function is_free = isCollisionFreeInCspace(robot, q1, q2, obstacles, T_base, step_scale_factor)
    % 在 C-space 中检查从 q1 到 q2 的线性插值路径是否无碰撞
    if nargin < 6, step_scale_factor = 100; end % 默认值

    dist = norm(q2 - q1); % 计算关节空间距离
    adaptive_steps = max(ceil(dist * step_scale_factor), 2); % 至少 2 步 (起点和终点)
    %adaptive_steps
    t_vals = linspace(0, 1, adaptive_steps)';
    delta_q = q2 - q1;                               % 行向量
    
    path_q = q1 + t_vals .* delta_q;
    is_free = 1;
    for i = 1:size(path_q, 1)
        q_test = path_q(i, :);
        % 检查每个中间点 (使用统一接口)
        [col_any, collision_link, ~] = collision_detect_unified(robot, q_test, obstacles, T_base);
        if ~col_any 
            is_free = 1;% 【1】无碰撞 → 安全      
        else
            if any(ismember(collision_link, [1, 4])) % 【2】有碰撞，判断类型
                is_free = 0; % 碰撞 1 或 4 → 禁止
                break;
            else
                is_free = -1;% 碰撞 2 或 3 → 允许
                break;
            end
        end
    end
end

function path_q = extract_path(tree, goal_idx)
    path_q = [];
    current_idx = goal_idx;
    while current_idx ~= 0
        path_q = [tree.nodes(current_idx, :); path_q];
        current_idx = tree.parent(current_idx);
    end
end

% function smoothed_path_q = smooth_path_in_cspace(path_q, robot, obstacles, T_base, window_size)
%     % 使用移动平均平滑路径，并验证平滑后的路径
%     n = size(path_q, 1);
%     if n <= window_size
%         smoothed_path_q = path_q;
%         return;
%     end
% 
%     smoothed_path_q = zeros(size(path_q));
%     half_window = floor(window_size / 2);
% 
%     for i = 1:n
%         start_idx = max(1, i - half_window);
%         end_idx = min(n, i + half_window);
%         smoothed_path_q(i, :) = mean(path_q(start_idx:end_idx, :), 1);
%     end
% 
%     % 验证平滑后的路径是否仍然无碰撞 (可选，如果平滑步数不多，风险较低)
%     % 这里为了效率，仅采样验证一部分点
%     verify_steps = 50;
%     if n > verify_steps
%         indices_to_verify = round(linspace(1, n, verify_steps));
%         for i = 1:length(indices_to_verify)
%             idx = indices_to_verify(i);
%             q_test = smoothed_path_q(idx, :);
%             [col_any, ~, ~] = collision_detect_unified(robot, q_test, obstacles, T_base); % 新调用
%             if col_any % 检查任何障碍物
%                 warning('平滑路径在第 %d 个点处检测到碰撞，可能需要调整平滑参数或增加验证步数。', idx);
%                 % 可以选择返回原始路径或截断
%                 smoothed_path_q = path_q; % 保守起见，返回原始路径
%                 return;
%             end
%         end
%     end
% end
function smoothed_path_q = smooth_path_in_cspace(path_q, robot, obstacles, T_base, spline_degree, num_samples)
    % 使用B样条曲线平滑路径，并验证平滑后的路径
    % 
    % 输入参数:
    %   path_q: 原始路径点 (n x dof 矩阵)
    %   robot: 机器人模型
    %   obstacles: 障碍物列表
    %   T_base: 机器人基座变换矩阵
    %   spline_degree: B样条曲线次数 (推荐 3 或 4)
    %   num_samples: 采样点数量 (决定平滑度和分辨率)
    %
    % 输出:
    %   smoothed_path_q: 平滑后的路径点
    
    % 设置默认参数
    if nargin < 5 || isempty(spline_degree)
        spline_degree = 3;  % 三次B样条，平衡平滑度和保真度
    end
    
    if nargin < 6 || isempty(num_samples)
        num_samples = max(100, size(path_q, 1) * 2);  % 默认采样点数
    end
    
    n = size(path_q, 1);
    dof = size(path_q, 2);
    
    % 检查路径点数量是否足够
    if n < spline_degree + 1
        warning('路径点数量不足，无法构造 %d 次B样条曲线。返回原始路径。', spline_degree);
        smoothed_path_q = path_q;
        return;
    end
    
    % ========== B样条曲线平滑 ==========
    
    % 1. 参数化原始路径点 (使用弦长参数化)
    t_original = chord_length_parameterization(path_q);
    
    % 2. 生成新的参数值 (均匀采样)
    t_new = linspace(t_original(1), t_original(end), num_samples);
    
    % 3. 对每个自由度分别进行B样条插值
    smoothed_path_q = zeros(num_samples, dof);
    
    for j = 1:dof
        % 使用MATLAB的spline函数进行B样条插值
        % spline_degree控制曲线的平滑程度
        smoothed_path_q(:, j) = spline_interpolation(t_original, path_q(:, j), t_new, spline_degree);
    end
    
    % ========== 路径验证 ==========
    
    % 验证平滑后的路径是否仍然无碰撞
    verify_steps = min(100, num_samples);  % 验证100个点或全部点
    indices_to_verify = round(linspace(1, num_samples, verify_steps));
    
    collision_detected = false;
    collision_idx = 0;
    
    for i = 1:length(indices_to_verify)
        idx = indices_to_verify(i);
        q_test = smoothed_path_q(idx, :);
        
        % 调用碰撞检测函数
        [col_any, ~, ~] = collision_detect_unified(robot, q_test, obstacles, T_base);
        
        if col_any
            collision_detected = true;
            collision_idx = idx;
            break;
        end
    end
    
    % 如果检测到碰撞，采取保守策略
    if collision_detected
        warning('B样条平滑路径在第 %d 个点处检测到碰撞。', collision_idx);
        warning('建议: 1) 减小spline_degree  2) 增加原始路径点密度  3) 调整障碍物');
        
        % 可选策略1: 返回原始路径
        % smoothed_path_q = path_q;
        
        % 可选策略2: 尝试降低平滑度重新计算
        if spline_degree > 2
            warning('尝试使用二次B样条重新平滑...');
            smoothed_path_q = smooth_path_in_cspace(path_q, robot, obstacles, T_base, 2, num_samples);
        else
            % 二次B样条仍然碰撞，返回原始路径
            warning('二次B样条仍然碰撞，返回原始路径');
            smoothed_path_q = path_q;
        end
    end
end
% ========== 辅助函数 ==========

function t = chord_length_parameterization(points)
    % 弦长参数化: 根据点之间的距离分配参数值
    n = size(points, 1);
    t = zeros(n, 1);
    
    for i = 2:n
        dist = norm(points(i, :) - points(i-1, :));
        t(i) = t(i-1) + dist;
    end
    
    % 归一化到 [0, 1]
    if t(end) > 0
        t = t / t(end);
    end
end

function y_new = spline_interpolation(t, y, t_new, degree)
    % B样条插值函数
    % 使用MATLAB的spapi函数 (需要Curve Fitting Toolbox)
    % 如果没有该工具箱，使用spline函数作为备选
    
    try
        % 方法1: 使用spapi (更精确的B样条)
        sp = spapi(degree + 1, t, y);  % degree+1 是样条阶数
        y_new = fnval(sp, t_new);
    catch
        % 方法2: 使用spline函数 (三次样条)
        warning('使用spline函数替代spapi (需要Curve Fitting Toolbox)');
        y_new = spline(t, y, t_new);
    end
end
function draw_obstacles(obstacles)
    % DRAW_OBSTACLES 绘制障碍物集合
    %
    %   输入:
    %       obstacles     : 障碍物结构体数组

    for i = 1:length(obstacles)
        obs = obstacles(i);
        switch obs.type
            case 'cylinder'
                draw_obstacle_cylinder(obs.params.C, obs.params.D, obs.params.radius, obs.params.color, obs.params.alpha);
            case {'cuboid', 'cuboid-body'} % 可以将相同绘制方式的不同类型放在一个case里
                draw_cuboid_with_faces(obs.params.vertices, obs.params.color, obs.params.alpha);
            case 'sphere'
                draw_obstacle_sphere(obs.params.center, obs.params.radius, obs.params.color, obs.params.alpha);
            otherwise
                warning('未知障碍物类型: %s, 跳过绘制。', obs.type);
        end
    end
end

function visualize_path_animation(robot, path_q, T_base, obstacles, save_animation, step_scale_factor)
    % 动画演示规划的路径（插值平滑+动画导出版）
    % 输入参数：
    %   robot              - 机械臂模型
    %   path_q             - 路径关节角矩阵 (N×7)，N为路径点数量
    %   T_base             - 基座变换矩阵
    %   obstacles          - 障碍物结构体数组
    %   save_animation     - 可选，布尔值，是否导出动画（默认false）
    %   step_scale_factor  - 可选，插值步长缩放因子，用于根据距离调整插值步数（默认50）

    if nargin < 5, save_animation = false; end
    if nargin < 6, step_scale_factor = 50; end % 默认缩放因子

    % ====================== 配置参数 ======================
    setup_plot_environment('机械臂路径规划演示');
    pause_time = 0.05;       % 插值帧的暂停时间（秒）
    frame_rate = 30;         % 导出动画的帧率（fps）
    save_path = 'arm_path_animation.avi'; % 动画保存路径（支持.avi/.mp4）

    % 绘制静态元素（仅绘制1次，避免重复）
    [~,right]=draw_human_body([0,0,0,0,0,0,0], [0,0,0,0,0,0,0]);
    delete(right);
    % --- 绘制障碍物 ---
    for i = 1:length(obstacles)
         obs = obstacles(i);
         if strcmp(obs.type, 'cylinder')
             draw_obstacle_cylinder(obs.params.C, obs.params.D, obs.params.radius, obs.params.color, obs.params.alpha);
         elseif strcmp(obs.type, 'cuboid')
             draw_cuboid_with_faces(obs.params.vertices, obs.params.color, obs.params.alpha);
         elseif strcmp(obs.type, 'sphere') % 如果你实现了球体
             draw_obstacle_sphere(obs.params.center, obs.params.radius, obs.params.color, obs.params.alpha);
         end
    end
    % --- 绘制障碍物结束 ---

    % ====================== 边界检查 ======================
    n = size(path_q, 1);
    if n < 2
        fprintf('路径点数量不足，无法演示动画！\n');
        return;
    end

    % ====================== 初始化动画保存对象 ======================
    vidObj = [];
    if save_animation
        % 创建VideoWriter对象，设置帧率和编码格式
        vidObj = VideoWriter(save_path);
        vidObj.FrameRate = frame_rate;
        open(vidObj); % 打开写入流
        fprintf('📽️ 开始录制动画，将保存至：%s\n', fullfile(pwd, save_path));
    end

    % 初始化机械臂句柄（数组），用于后续批量删除
    hand = [];

    % ====================== 插值动画主循环 ======================
    for i = 1:n-1
        % 1. 获取当前和下一个路径点的关节角
        q_current = path_q(i, :);
        q_next = path_q(i+1, :);

        % 2. 根据距离计算自适应插值步数
        dist = norm(q_next - q_current); % 计算关节空间距离
        adaptive_interp_steps = max(ceil(dist * step_scale_factor), 1); % 至少 1 步

        % 3. 生成相邻路径点间的插值关节角（线性插值）
        q_interp = linspace(0, 1, adaptive_interp_steps)';
        q_frames = q_current + q_interp * (q_next - q_current);

        % 4. 逐帧绘制插值后的机械臂
        for j = 1:adaptive_interp_steps
            % ---- 核心：删除上一帧的机械臂，避免重叠 ----
            if ~isempty(hand) && all(ishandle(hand))
                delete(hand);  % 删除上一帧的机械臂对象
                hand = [];     % 清空对象句柄
            end

            % ---- 绘制当前插值帧的机械臂 ----
            q_frame = q_frames(j, :);
            link_points = get_link_points(robot, q_frame, T_base);
            hand = plot_arm_structure_fixed(link_points, 'b', 'Arm');  % 保存当前帧句柄

            % ---- 更新标题和绘图 ----
            title(sprintf('路径段 %d/%d | 插值帧 %d/%d (距离: %.3f, 步数: %d)', ...
                  i, n-1, j, adaptive_interp_steps, dist, adaptive_interp_steps), ...
                  'FontSize', 14, 'FontWeight', 'bold');
            drawnow;  % 强制刷新绘图

            % ---- 写入动画帧（如果开启保存） ----
            if save_animation && all(ishandle(hand))
                frame = getframe(gcf); % 获取当前窗口帧
                writeVideo(vidObj, frame); % 写入视频
            end

            pause(pause_time); % 实时演示暂停
        end
    end

    % 关闭动画保存对象
    if save_animation && ishandle(vidObj)
        close(vidObj);
        fprintf('✅ 动画演示完成！已保存至：%s\n', fullfile(pwd, save_path));
    else
        fprintf('✅ 动画演示完成（使用自适应插值）。\n');
    end
end