% 七轴机械臂逆运动学求解
% 使用迭代法求解七轴机械臂的逆运动学问题
%右机械臂
%% 主函数
function inverse_kine()
    % 清空工作区和命令窗口
    clc;
    clear;
    
    % 创建七轴机械臂模型
    robot = create_7dof_robot();
    
    % 显示机械臂初始状态
    q_init = [0, 0, 0, 0, 0, 0, 0];  % 初始关节角度（行向量）
    % figure(1);
    % robot.plot(q_init);
    % title('七轴机械臂初始状态');
    
    % 设置目标位姿
    target_pose = transl(0.1064, -0.2732, 0.3920) * (trotz(158.1234)* troty(-7.2862)* trotx(-69.1188))';
    %target_pose
    % 多初值尝试策略
    best_q = q_init;
    best_error = inf;
    success = false;
    current_q_init = q_init;  % 第一次使用零位姿态
    % 求解逆运动学
    [q_sol, current_success, final_error] = inverse_kinematics_solve(robot, target_pose, current_q_init);
    
    % 更新最佳结果
    if current_success || (final_error < best_error)
        best_q = q_sol;
        best_error = final_error;
        success = current_success;
    end
    
    % 显示最终结果
    if success
        disp('逆运动学求解成功！');
        disp('关节角度结果（弧度）:');
        disp(best_q);
        disp('关节角度结果（角度）:');
        disp(best_q*180/pi);
        % 验证结果
        T_result = robot.fkine(best_q);
        disp('目标位姿:');
        disp(target_pose);
        disp('求解结果位姿:');
        disp(T_result);


        % 提取位置误差
        if isobject(T_result) || isstruct(T_result)
            % 如果是对象或结构体，使用transl函数可能返回不同格式
            p_current = T_result.t;  % 直接获取平移向量
        else
            % 如果是矩阵
            p_current = T_result(1:3, 4);
        end
        
        if isobject(target_pose) || isstruct(target_pose)
            p_target = target_pose.t;
        else
            p_target = target_pose(1:3, 4);
        end
        
        % 确保p_current和p_target是3x1列向量
        p_current = p_current(:);
        p_target = p_target(:);
        
        % 计算位置误差
        dp = p_target - p_current;  % 3×1列向量
        
        % 计算误差
        pos_error = norm(dp);
        disp(['六维范数误差: ', num2str(pos_error)]);
        
        % % 显示最终状态
        % figure(2);
        % robot.plot(best_q);
        % %robot.plot(best_q, 'PreservePlot', false);
        % title('七轴机械臂最终状态');
        
        %动画演示
        figure(1);
        steps = 50;
        q_traj = zeros(steps, 7);
        for i = 1:steps
            q_traj(i, :) = q_init + (best_q - q_init) * (i-1)/(steps-1);
        end

        for i = 1:steps
            robot.plot(q_traj(i, :));
            title('七轴机械臂运动轨迹');
            drawnow;
            pause(0.05);
        end
    else
        disp(['逆运动学求解失败！最佳误差: ', num2str(best_error)]);
    end
end

%% 创建七轴机械臂模型
function robot = create_7dof_robot()
    % 使用SerialLink创建机械臂模型
    % 注意：这里使用的DH参数需要根据实际机械臂进行调整
    torso_height = 0.13665; % 躯干高度 (本地基座偏移)
    d2 = 0.21095;    % 肩部到肘部的距离
    d4 = 0.18105;    % 肘部到腕部的距离
    d6 = 0.12555;    % 腕部到末端的距离
    % 创建连杆
    L(1) = Link('revolute', 'd', torso_height, 'a', 0, 'alpha', 0, 'offset', 0, 'modified');
    L(2) = Link('revolute', 'd', 0, 'a', 0, 'alpha', -pi/2, 'offset', -pi/2, 'modified');
    L(3) = Link('revolute', 'd', d2, 'a', 0, 'alpha', pi/2, 'offset', pi/2, 'modified');
    L(4) = Link('revolute', 'd', 0, 'a', 0, 'alpha', pi/2, 'offset', 0, 'modified');
    L(5) = Link('revolute', 'd', d4, 'a', 0, 'alpha', -pi/2, 'offset', 0, 'modified');
    L(6) = Link('revolute', 'd', 0, 'a', 0, 'alpha', pi/2, 'offset', 0, 'modified');
    L(7) = Link('revolute', 'd', d6, 'a', 0, 'alpha', -pi/2, 'offset', 0, 'modified');

    % 设置关节限位
    for i = 1:7
        L(i).qlim = [-pi, pi];
    end
    
    % 创建机械臂模型
    robot = SerialLink(L, 'name', '7-DOF Robot');
end

%% 逆运动学求解函数
function [q_sol, success, final_error] = inverse_kinematics_solve(robot, T_target, q_init)
    % 参数设置
    max_iter = 1000;      % 最大迭代次数
    epsilon = 0.000001;      % 收敛阈值
    lambda_max = 0.1;     % 最大阻尼因子
    sigma_0 = 100;       % 奇异值阈值 条件数阈值
    step_size = 0.5;      % 步长因子
    manipulability_threshold = 0.01; % 可操作度阈值ε
    
    % 初始化
    q = q_init;
    success = false;
    error_history = zeros(1, max_iter);  % 预分配误差历史数组
    stagnation_count = 0;
    manipulability_history = zeros(1, max_iter); % 记录可操作度历史
    T_target
    % 获取关节限位信息用于零空间优化
    q_min = zeros(7,1);
    q_max = zeros(7,1);
    for j = 1:7
        q_min(j) = robot.links(j).qlim(1);
        q_max(j) = robot.links(j).qlim(2);
    end
    
    % 迭代求解
    for i = 1:max_iter
        % 检查当前关节角是否包含NaN
        % if any(isnan(q))
        %     disp('警告: 关节角包含NaN值，重置迭代过程');
        %     q = q_init;  % 重置为初始值
        %     continue;
        % end
        
        T_current = robot.fkine(q); % 计算当前位姿
        
        delta_x = compute_pose_error(T_current, T_target); % 计算位姿误差
        error_norm = norm(delta_x);
        error_history(i) = error_norm; 
        
        % 显示当前迭代信息
        if mod(i, 50) == 0 || i == 1
            disp(['迭代: ', num2str(i), ', 误差: ', num2str(error_norm)]);
            T_current
        end
        
        % 检查是否收敛
        if error_norm < epsilon
            success = true;
            disp(['成功收敛! 迭代次数: ', num2str(i), ', 最终误差: ', num2str(error_norm)]);
            error_history = error_history(1:i);  % 截断未使用的部分
            manipulability_history = manipulability_history(1:i); % 截断可操作度历史
            break;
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
        % q_mid = (q_max + q_min) / 2;
        m = zeros(7,1);
        for j = 1:7
            m(j) = (q(j) - (q_max(j) + q_min(j))/2) / (q_max(j) - q_min(j));
        end
        
        % 使用新的自运动计算方法
        k = 0.05;  % 增益系数
        q_null = zeros(7,1);
        for j = 1:7
            % 避免m为0导致的问题
            m_safe = m(j);
            if abs(m_safe) < 1e-6
                m_safe = 1e-6 * sign(m_safe);
                if m_safe == 0
                    m_safe = 1e-6;
                end
            end
            
            % 关节速度计算: k × ln((1+m)/m)
            if m_safe > 0
                q_null(j) = -k * log((1 + m_safe) / m_safe);
            else
                q_null(j) = k * log((1 - m_safe) / (-m_safe));
            end
        end
        
        % 根据可操作度选择求解方法
        if manipulability > manipulability_threshold
            % 不处在奇异位置，使用标准伪逆法(式14)
            % J⁺ = J^T(JJ^T)^(-1)
            J_pinv = J' / (J*J' + 1e-10*eye(6)); % 添加小量避免严格奇异

            N = eye(7) - J_pinv * J;
            % 更新关节角度（主任务 + 零空间优化）
            alpha = 0.01;  % 零空间任务权重
            dq = J_pinv * delta_x + alpha * N * q_null;
            
            if mod(i, 100) == 0
                disp(['可操作度: ', num2str(manipulability), ' > 阈值，使用标准伪逆法']);
            end
        else
            % 处在奇异位置，使用阻尼最小二乘法(式25)
            % 根据图片中的公式计算阻尼因子
            if sigma <= sigma_0
                lambda = 0;  % 非奇异区域，无需阻尼
            else
                lambda = lambda_max * sqrt((1 - sigma_0/sigma)^2);  % 奇异区域，动态调整阻尼因子
            end
            
            % 计算阻尼伪逆 J_D = J^T(JJ^T + λ²I)^(-1)
            J_pinv = J' /(J*J' + lambda^2*eye(6));

            %J_pinv = V / S * U';  % 阻尼伪逆
            
            % 计算零空间投影矩阵
            N = eye(7) - J_pinv * J;
            
            % 更新关节角度（主任务 + 零空间优化）
            alpha = 0.01;  % 零空间任务权重
            dq = J_pinv * delta_x + alpha * N * q_null;
            
            if mod(i, 50) == 0
                disp(['可操作度: ', num2str(manipulability), ' <= 阈值，使用阻尼最小二乘法']);
            end
        end
        
        % % 检查dq是否包含NaN
        % if any(isnan(dq))
        %     disp('警告: 计算的关节增量包含NaN值');
        % 
        %     % 尝试使用更简单的阻尼最小二乘求解
        %     lambda_safe = 0.1;  % 使用安全的阻尼因子
        %     J_pinv_safe = J' / (J*J' + lambda_safe^2*eye(6));
        %     dq = J_pinv_safe * delta_x;
        % 
        %     if any(isnan(dq))
        %         disp('错误: 安全求解方法仍然产生NaN，跳过当前迭代');
        %         continue;
        %     end
        % end
        
        % 检查是否陷入局部最小值
        if i > 10
            recent_errors = error_history(max(1, i-9):i);
            if std(recent_errors) < epsilon  % 如果最近的误差变化很小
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
            if step_size < 0.01
                disp('步长过小，算法终止');
                error_history = error_history(1:i);  % 截断未使用的部分
                manipulability_history = manipulability_history(1:i);
                break;
            end
        end
    end
    
    % 记录最终误差
    final_error = error_norm;
    
    if ~success
        disp(['未收敛! 最大迭代次数: ', num2str(max_iter), ', 最终误差: ', num2str(error_norm)]);
        
        % 绘制误差变化曲线
        figure;
        subplot(2,1,1);
        plot(1:length(error_history), error_history);
        title('逆运动学求解误差变化');
        xlabel('迭代次数');
        ylabel('误差范数');
        grid on;
        
        % 绘制可操作度变化曲线
        subplot(2,1,2);
        plot(1:length(manipulability_history), manipulability_history);
        hold on;
        plot([1, length(manipulability_history)], [manipulability_threshold, manipulability_threshold], 'r--');
        title('可操作度变化');
        xlabel('迭代次数');
        ylabel('可操作度值');
        legend('可操作度', '阈值');
        grid on;
    end
    
    q_sol = q;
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
