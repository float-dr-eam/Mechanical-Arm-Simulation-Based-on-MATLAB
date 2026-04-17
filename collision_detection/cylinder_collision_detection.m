% 单右机械臂圆柱体包络碰撞检测仿真（支持动画导出）
clear; clc; close all;

%% 1. 参数设置
SAVE_ANIMATION = true;     % 设置为true导出动画
ANIMATION_FPS = 10;        % 动画帧率
ANIMATION_FILENAME = 'robot_arm_collision_simulation.mp4'; % 动画文件名
STEPS = 50;                % 仿真步数

%% 2. 调用人体化机械臂创建函数
right_arm = create_human_robot('right');

% 关节初始角度（人体自然下垂姿态）
q_init_right = [0, 0, 0, 0, 0, 0, 0];

% 创建合理的三维运动序列
q_range_right = zeros(STEPS, 7);

% 第3关节：肩部外展/内收 (在XY平面运动)
q_range_right(:, 2) = linspace(0, pi/2, STEPS)';

% 第5关节：肘部屈伸 (在XZ平面运动)
q_range_right(:, 4) = linspace(0, pi/2, STEPS)';

% 第2关节：肩部屈伸 (增加YZ平面运动)
q_range_right(:, 6) = linspace(0, -pi/2, STEPS)';

%% 3. 障碍物参数设置
obstacle_C = [0.0, -0.15, 0];      % 障碍物中心线端点1
obstacle_D = [0.0, -0.15, 0.4];    % 障碍物中心线端点2
r_obstacle = 0.05;                 % 障碍物包络圆柱体半径

%% 4. 初始化动画录制（如果启用）
if SAVE_ANIMATION
    fprintf('准备录制动画...\n');
    video_writer = VideoWriter(ANIMATION_FILENAME, 'MPEG-4');
    video_writer.FrameRate = ANIMATION_FPS;
    video_writer.Quality = 95;  % 质量1-100，越高越清晰
    open(video_writer);
end

%% 5. 仿真与碰撞检测可视化
figure('Position', [100, 100, 1200, 600], 'Color', 'white');

% 左图：三维视图
subplot(1,2,1); 
hold on; grid on; axis equal;
xlabel('X坐标(m)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Y坐标(m)', 'FontSize', 11, 'FontWeight', 'bold');
zlabel('Z坐标(m)', 'FontSize', 11, 'FontWeight', 'bold');
title('右机械臂运动与碰撞检测仿真', 'FontSize', 12, 'FontWeight', 'bold');

% 设置更好的三维视角
view(-135, 30);
rotate3d on;

% 设置坐标轴范围
xlim([-0.6, 0.5]); ylim([-0.6, 0.5]); zlim([0, 1.2]);

% 设置光照和背景
% light('Position', [1, -1, 1], 'Style', 'infinite');
% lighting gouraud;
% material dull;
% ax = gca;
% ax.GridAlpha = 0.3;
% ax.Box = 'on';

% 绘制障碍物（更美观的圆柱体）
draw_obstacle_cylinder(obstacle_C, obstacle_D, r_obstacle);

% 绘制基座
plot3([0 0], [0 0], [0 0.1299], 'k', 'LineWidth', 3);

% 初始化右臂绘图句柄
[right_arm_plot, joint_handles] = draw_robot_enhanced(right_arm, q_init_right, 'b');

% 右图：碰撞状态记录
subplot(1,2,2); 
hold on; grid on;
xlabel('运动步数', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('碰撞状态', 'FontSize', 11, 'FontWeight', 'bold');
title('碰撞状态记录', 'FontSize', 12, 'FontWeight', 'bold');

right_collision_rec = zeros(STEPS, 1);
step_axis = 1:STEPS;
right_plot = plot(step_axis(1), right_collision_rec(1), 'b-s', ...
    'LineWidth', 2, 'MarkerSize', 8, 'MarkerFaceColor', 'b');

% 添加碰撞标记点
collision_marker = plot(NaN, NaN, 'ro', 'MarkerSize', 10, ...
    'MarkerFaceColor', 'r', 'Visible', 'off');

legend({'右臂碰撞状态', '碰撞时刻'}, 'Location', 'best', 'FontSize', 10);
ylim([-0.2, 1.2]);
xlim([1, STEPS]);

% 碰撞统计文本
stats_text = text(STEPS*0.7, 0.9, '', 'FontSize', 10, 'FontWeight', 'bold');

%% 6. 动态仿真循环
fprintf('开始三维仿真...\n');

% 存储高亮对象句柄
highlight_handles = [];
collision_steps = [];

for step = 1:STEPS
    % 获取当前关节角度
    q_right = q_range_right(step, :)';
    
    % 碰撞检测
    [right_collision, right_link] = collision_detect(right_arm, q_right, obstacle_C, obstacle_D, r_obstacle);
    
    % 记录碰撞状态
    right_collision_rec(step) = right_collision;
    
    % 如果发生碰撞，记录步数
    if right_collision && isempty(collision_steps)
        collision_steps = [collision_steps, step];
    elseif right_collision && step > collision_steps(end) + 5
        % 只记录间隔较大的碰撞
        collision_steps = [collision_steps, step];
    end
    
    % 获取连杆端点
    link_points = get_link_points(right_arm, q_right);
    
    % % 删除之前的高亮对象
    % if ~isempty(highlight_handles)
    %     for h_idx = 1:length(highlight_handles)
    %         if isvalid(highlight_handles(h_idx))
    %             delete(highlight_handles(h_idx));
    %         end
    %     end
    %     highlight_handles = [];
    % end
    
    % 更新机械臂姿态
    update_robot_plot_enhanced(right_arm_plot, joint_handles, link_points, 'b');
    
    % 高亮显示碰撞连杆
    if right_collision && ~isempty(right_link)
        fprintf('步数 %d: 检测到碰撞！碰撞连杆: %s\n', step, mat2str(right_link));
        
        % 高亮碰撞连杆（使用不同的颜色）
        colors = {'r', 'm', [1,0.5,0], [0.5,0,0.5]}; % 红、品红、橙色、紫色
        for i = 1:length(right_link)
            link_idx = right_link(i);
            if link_idx >= 1 && link_idx <= 7
                color_idx = mod(i-1, length(colors)) + 1;
                
                % 绘制加粗的碰撞连杆
                h1 = plot3([link_points(link_idx,1), link_points(link_idx+1,1)], ...
                          [link_points(link_idx,2), link_points(link_idx+1,2)], ...
                          [link_points(link_idx,3), link_points(link_idx+1,3)], ...
                          'Color', colors{color_idx}, 'LineWidth', 5, 'LineStyle', '-');
                
                % % 在碰撞点添加标记
                % mid_point = (link_points(link_idx,:) + link_points(link_idx+1,:)) / 2;
                % h2 = plot3(mid_point(1), mid_point(2), mid_point(3), 'p', ...
                %           'Color', colors{color_idx}, 'MarkerSize', 20, ...
                %           'MarkerFaceColor', colors{color_idx});
                
                highlight_handles = [highlight_handles, h1];
            end
        end
    end
    
    % 更新碰撞状态图
    set(right_plot, 'XData', step_axis(1:step), 'YData', right_collision_rec(1:step));
    
    % 更新碰撞标记
    if ~isempty(collision_steps)
        set(collision_marker, 'XData', collision_steps, ...
                             'YData', ones(size(collision_steps)), ...
                             'Visible', 'on');
    end
    
    % 更新碰撞统计
    collision_count = sum(right_collision_rec(1:step));
    collision_percent = 100 * collision_count / step;
    set(stats_text, 'String', sprintf('碰撞次数: %d\n碰撞率: %.1f%%', ...
        collision_count, collision_percent));
    
    % 更新标题显示当前步数
    subplot(1,2,1);
    title_str = sprintf('右机械臂碰撞检测仿真 (步数: %d/%d)', step, STEPS);
    if right_collision
        title_str = [title_str, ' - 碰撞!'];
    end
    title(title_str, 'FontSize', 12, 'FontWeight', 'bold', ...
          'Color', right_collision_rec(step)*[1,0,0] + (1-right_collision_rec(step))*[0,0,1]);
    
    % 绘制当前帧（确保图形完全渲染）
    drawnow;
    
    % 捕获当前帧并保存到视频（如果启用）
    if SAVE_ANIMATION
        frame = getframe(gcf);
        writeVideo(video_writer, frame);
    end
    
    pause(0.05);  % 控制仿真速度
end

%% 7. 完成动画录制（如果启用）
if SAVE_ANIMATION
    close(video_writer);
    fprintf('动画已保存至: %s\n', ANIMATION_FILENAME);
end

%% 8. 显示最终统计结果
fprintf('\n===== 仿真统计结果 =====\n');
fprintf('总步数: %d\n', STEPS);
fprintf('碰撞次数: %d\n', sum(right_collision_rec));
fprintf('碰撞率: %.2f%%\n', 100*sum(right_collision_rec)/STEPS);
if ~isempty(collision_steps)
    fprintf('碰撞发生步数: %s\n', mat2str(collision_steps));
end

%% 9. 添加保存数据按钮（可选）
% 创建UI按钮保存仿真数据
uicontrol('Style', 'pushbutton', 'String', '保存仿真数据', ...
    'Position', [20, 20, 100, 30], 'Callback', @save_simulation_data);

%% 10. 辅助函数定义
% 10.1 绘制障碍物圆柱体（增强版）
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
% 10.2 旋转矩阵计算
function R = rotation_matrix(axis, angle)
    % 绕任意轴旋转的罗德里格斯旋转公式
    axis = axis / norm(axis);
    ux = axis(1); uy = axis(2); uz = axis(3);
    c = cos(angle); s = sin(angle); C = 1-c;
    
    R = [ux*ux*C + c,    ux*uy*C - uz*s, ux*uz*C + uy*s;
         uy*ux*C + uz*s, uy*uy*C + c,    uy*uz*C - ux*s;
         uz*ux*C - uy*s, uz*uy*C + ux*s, uz*uz*C + c];
end

% 10.3 绘制增强版机械臂
function [link_plot, joint_handles] = draw_robot_enhanced(robot, q, color)
    link_points = get_link_points(robot, q);
    
    % 绘制连杆（使用更粗的线条）
    link_plot = plot3(link_points(:,1), link_points(:,2), link_points(:,3), ...
                      [color '-'], 'LineWidth', 5, 'Marker', 'none');
    
    % 绘制关节（不同大小的球体）
    joint_handles = gobjects(size(link_points,1), 1);
    for i = 1:size(link_points,1)
        if i == 1
            % 基座（大黑色球体）
            joint_handles(i) = plot3(link_points(i,1), link_points(i,2), link_points(i,3), ...
                                    'ko', 'MarkerSize', 12, 'MarkerFaceColor', 'k', 'LineWidth', 2);
        elseif i <= 4
            % 肩部关节（中号球体）
            joint_handles(i) = plot3(link_points(i,1), link_points(i,2), link_points(i,3), ...
                                    [color 'o'], 'MarkerSize', 10, 'MarkerFaceColor', color, 'LineWidth', 1.5);
        else
            % 肘部和腕部关节（小号球体）
            joint_handles(i) = plot3(link_points(i,1), link_points(i,2), link_points(i,3), ...
                                    [color 'o'], 'MarkerSize', 8, 'MarkerFaceColor', color, 'LineWidth', 1);
        end
    end
    
    % 末端执行器（黄色方块）
    plot3(link_points(end,1), link_points(end,2), link_points(end,3), ...
          'ks', 'MarkerSize', 14, 'MarkerFaceColor', 'y', 'LineWidth', 2);
end

% 10.4 更新增强版机械臂姿态
function update_robot_plot_enhanced(link_plot, joint_handles, link_points, ~)
    % 更新连杆
    set(link_plot, 'XData', link_points(:,1), ...
                   'YData', link_points(:,2), ...
                   'ZData', link_points(:,3));
    
    % 更新关节
    for i = 1:length(joint_handles)
        set(joint_handles(i), 'XData', link_points(i,1), ...
                              'YData', link_points(i,2), ...
                              'ZData', link_points(i,3));
    end
end

% 10.5 人体化机械臂创建函数
function robot = create_human_robot(side)
    d2 = 0.2153;    % 肩部到肘部的距离
    d4 = 0.2163;    % 肘部到腕部的距离
    d6 = 0.1206;    % 腕部到末端的距离
    torso_height = 0.1299; % 躯干高度
    
    % 使用Modified DH参数
    L(1) = Link('revolute', 'd', 0, 'a', 0, 'alpha', 0, 'offset', 0, 'modified');
    L(2) = Link('revolute', 'd', 0, 'a', 0, 'alpha', -pi/2, 'offset', -pi/2, 'modified');
    L(3) = Link('revolute', 'd', d2, 'a', 0, 'alpha', pi/2, 'offset', pi/2, 'modified');
    L(4) = Link('revolute', 'd', 0, 'a', 0, 'alpha', pi/2, 'offset', 0, 'modified');
    L(5) = Link('revolute', 'd', d4, 'a', 0, 'alpha', -pi/2, 'offset', 0, 'modified');
    L(6) = Link('revolute', 'd', 0, 'a', 0, 'alpha', pi/2, 'offset', 0, 'modified');
    L(7) = Link('revolute', 'd', d6, 'a', 0, 'alpha', -pi/2, 'offset', 0, 'modified');
    
    for i = 1:7
        L(i).qlim = [-pi, pi];
    end
    
    base_offset = [1, 0, 0, 0;
                   0, 1, 0, 0;
                   0, 0, 1, torso_height;  
                   0, 0, 0, 1];
    
    robot = SerialLink(L, 'name', 'Right Arm');
    robot.base = base_offset;
    
    fprintf('创建%s机械臂完成\n', side);
end

% 10.6 正运动学求解连杆端点坐标
function link_points = get_link_points(robot, q)
    if isrow(q)
        q = q';
    end
    
    link_points = zeros(8, 3);
    base_obj = robot.base;
    
    if isa(base_obj, 'SE3')
        T = base_obj.T;
    else
        T = base_obj;
    end
    
    link_points(1, :) = T(1:3, 4)';
    
    for i = 1:7
        T_i = robot.links(i).A(q(i));
        if isa(T_i, 'SE3')
            T_i_matrix = T_i.T;
        else
            T_i_matrix = T_i;
        end
        
        T = T * T_i_matrix;
        link_points(i+1, :) = T(1:3, 4)';
    end
end

% 10.7 线段间最小距离计算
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

% 10.8 点到线段距离计算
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

% 10.9 碰撞检测函数
function [collision_flag, collision_link] = collision_detect(robot, q, obstacle_C, obstacle_D, r_obstacle)
    collision_flag = false;
    collision_link = [];
    
    % 各连杆包络圆柱体半径
    link_radius = [0.05, 0.05, 0.05, 0.04, 0.04, 0.03, 0.03];
    
    % 安全裕度
    safety_margin = 0.02;
    
    % 获取连杆端点坐标
    link_points = get_link_points(robot, q);
    
    % 遍历所有连杆
    for i = 1:7
        line1_start = link_points(i, :);
        line1_end = link_points(i+1, :);
        
        % 计算直线间最小距离
        dis = line_min_distance(line1_start, line1_end, obstacle_C, obstacle_D);
        
        % 判断是否碰撞
        if dis <= link_radius(i) + r_obstacle + safety_margin
            collision_flag = true;
            collision_link = [collision_link, i];
        end
    end
end

% 10.10 保存仿真数据回调函数
function save_simulation_data(~, ~)
    % 创建时间戳
    timestamp = datestr(now, 'yyyy-mm-dd_HH-MM-SS');
    filename = sprintf('collision_simulation_data_%s.mat', timestamp);
    
    % 保存关键变量
    save(filename, 'right_collision_rec', 'q_range_right', 'STEPS', ...
         'obstacle_C', 'obstacle_D', 'r_obstacle', 'collision_steps');
    
    fprintf('仿真数据已保存至: %s\n', filename);
    
    % 创建结果报告
    report_filename = sprintf('collision_report_%s.txt', timestamp);
    fid = fopen(report_filename, 'w');
    fprintf(fid, '===== 机械臂碰撞检测仿真报告 =====\n');
    fprintf(fid, '生成时间: %s\n', datestr(now));
    fprintf(fid, '总仿真步数: %d\n', STEPS);
    fprintf(fid, '碰撞次数: %d\n', sum(right_collision_rec));
    fprintf(fid, '碰撞率: %.2f%%\n', 100*sum(right_collision_rec)/STEPS);
    
    if ~isempty(collision_steps)
        fprintf(fid, '碰撞发生步数: %s\n', mat2str(collision_steps));
    end
    
    fprintf(fid, '\n障碍物参数:\n');
    fprintf(fid, '  中心线端点1: [%.3f, %.3f, %.3f]\n', obstacle_C);
    fprintf(fid, '  中心线端点2: [%.3f, %.3f, %.3f]\n', obstacle_D);
    fprintf(fid, '  半径: %.3f m\n', r_obstacle);
    
    fclose(fid);
    fprintf('结果报告已保存至: %s\n', report_filename);
end