% function dual_arm()
%     % 这是一个空的主函数，仅用于容纳下方的局部函数。
%     % 在实际使用中，您不需要运行此文件，而是将其中的函数作为工具库调用。
%     % 或者，您可以将此文件拆分为多个独立的 .m 文件。
%     % main_simulation.m
clear; clc; close all;

%% ===================== 测试1：双机械臂基础可视化 =====================
fprintf('=== 测试1：双机械臂基础可视化 ===\n');
% 1. 定义变换参数
T_S0_to_R0 = dh_matrix(0, -pi/2, 0.25, -pi/2);  % S0->R0变换
T_S0_to_L0 = dh_matrix(0, pi/2, 0.25, pi/2);    % S0->L0变换

% 2. 创建机械臂对象
right_arm = create_human_robot('right');
left_arm = create_human_robot('left');

% 3. 定义关节角度
q_right = [0, 0, 0, 0, 0, 0, 0];  % 右臂默认姿态
q_left = [0, 0, 0, 0, 0, 0, 0];             % 左臂目标姿态

% 4. 设置绘图环境
setup_plot_environment('双机械臂统一坐标系可视化');


% 5. 计算连杆点并绘制机械臂、绘制身体模型
draw_human_body(q_left,q_right);
% 6. 绘制坐标系
% 提取轴向量
R0_axes = T_S0_to_R0(1:3, 1:3)' * 0.08;
L0_axes = T_S0_to_L0(1:3, 1:3)' * 0.08;
R0_pos = T_S0_to_R0(1:3, 4)';
L0_pos = T_S0_to_L0(1:3, 4)';

% 绘制S0（全局坐标系）
plot_coordinate_frame([0,0,0], eye(3)*0.15, 'g', {'S0', 'S0', 'S0'});
text(0, 0, -0.05, 'S0', 'Color', 'g', 'FontWeight', 'bold');

% 绘制R0（右臂基座）
plot_coordinate_frame(R0_pos, R0_axes, 'b', {'R0', 'R0', 'R0'});
text(R0_pos(1), R0_pos(2), R0_pos(3)-0.05, 'R0', 'Color', 'b', 'FontWeight', 'bold');

% 绘制L0（左臂基座）
plot_coordinate_frame(L0_pos, L0_axes, 'r', {'L0', 'L0', 'L0'});
text(L0_pos(1), L0_pos(2), L0_pos(3)-0.05, 'L0', 'Color', 'r', 'FontWeight', 'bold');

legend('Location', 'best');
fprintf('双机械臂可视化完成！\n\n');
pause(1);  % 暂停2秒查看效果

%% ===================== 测试2：圆柱障碍物碰撞检测 =====================
fprintf('=== 测试2：圆柱障碍物碰撞检测 ===\n');
% 1. 定义圆柱障碍物参数
cylinder_C = [0.1, 0.58, -0.25];  % 圆柱起点
cylinder_D = [-0.1, 0.58, -0.25];  % 圆柱终点
cylinder_r = 0.08;             % 圆柱半径

% 2. 生成关节轨迹（从初始姿态到碰撞姿态）
% 修正后代码：逐关节线性插值生成轨迹矩阵
q_start = [0, pi/2, 0, pi/2, 0, -pi/2, 0]; % 起始关节角（1x7）
q_end = [0, 0, 0, 0, 0, 0, 0];             % 目标关节角（1x7）
steps = 30;                                % 插值步数
q_range = zeros(steps, 7);                 % 初始化Tx7轨迹矩阵

% 逐关节插值
for j = 1:7
    q_range(:, j) = linspace(q_start(j), q_end(j), steps);
end

% 3. 运行圆柱碰撞检测动画
animation_simulate_collision_cylinder(right_arm, q_range, T_S0_to_R0, ...
    cylinder_C, cylinder_D, cylinder_r, true, 'cylinder_collision.mp4', 10);
fprintf('圆柱碰撞检测动画完成！\n\n');
pause(1);

%% ===================== 测试3：长方体障碍物碰撞检测 =====================
fprintf('=== 测试3：长方体障碍物碰撞检测 ===\n');
% 1. 定义长方体障碍物参数
cube_x0 = -0.3; cube_y0 = -0.6; cube_z0 =-0.25;
cube_Lx = 0.15; cube_Ly = 0.15; cube_Lz = 0.3;
r=0.05;
cube_vertices = generate_cuboid_vertices(cube_x0, cube_y0, cube_z0, cube_Lx, cube_Ly, cube_Lz);
exp_vertices = expand_cuboid(cube_vertices, r);
% 2. 生成关节轨迹
q_start2 = [0, 0, 0, 0, 0, 0, 0];
q_end2 = [0, -pi/2, 0, -pi/2, 0, pi/2, 0];    % 会碰撞的姿态
q_range2 = zeros(steps, 7);                 % 初始化Tx7轨迹矩阵
% 逐关节插值
for j = 1:7
    q_range2(:, j) = linspace(q_start2(j), q_end2(j), steps);
end
% 3. 运行长方体碰撞检测动画
animation_simulate_collision_cuboid(left_arm, q_range2, T_S0_to_L0, ...
    exp_vertices, true, 'cuboid_collision.mp4', 10);
fprintf('长方体碰撞检测动画完成！\n\n');

%%
% 左臂轨迹（从默认姿态到碰撞姿态）
%steps=50;
q_left_start = [0, 0, 0, 0, 0, 0, 0];
q_left_end = [pi/2, pi/6, -pi/3, pi/3, 0, -pi/4, 0];
q_left_range = zeros(steps, 7);
for j = 1:7
    q_left_range(:, j) = linspace(q_left_start(j), q_left_end(j), steps);
end
% 右臂轨迹（从默认姿态到碰撞姿态）
q_right_start = [0, 0, 0, 0, 0, 0, 0];
q_right_end = [-pi/2, -pi/3, 0, -pi/4, 0, pi/3, 0];
q_right_range = zeros(steps, 7);
for j = 1:7
    q_right_range(:, j) = linspace(q_right_start(j), q_right_end(j), steps);
end
% 4. 运行完整碰撞检测动画
animation_simulate_full_collision(...
    left_arm, right_arm, q_left_range, q_right_range, ...
    T_S0_to_L0, T_S0_to_R0, ...
    true, 'full_collision.mp4', 10);
% end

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

function draw_human_body(q_left,q_right)
    % DRAW_HUMAN_BODY 绘制固定的人体躯干模型（长方体）
    
    % 1. 定义身体（躯干）的本地坐标（以S0为基座的相对坐标）
    body_width = 0.2;  % X方向宽度
    body_depth = 0.5;  % Y方向厚度
    body_height = -0.5; % Z方向高度
    body_x0 = -body_width/2;
    body_y0 = -body_depth/2;
    body_z0 = 0;
    body_vertices = generate_cuboid_vertices(body_x0, body_y0, body_z0, body_width, body_depth, body_height);%绘制身体
    draw_cuboid_with_faces(body_vertices, [0.5, 0.5, 0.5], 0.7);
    % 绘制基座
    plot3([0 0], [0.25   0.25+0.1299], [0 0], 'k', 'LineWidth', 3);
    plot3([0 0], [-0.25 -0.25-0.1299], [0 0], 'k', 'LineWidth', 3);
    % 1. 定义变换参数
    T_S0_to_R0 = dh_matrix(0, -pi/2, 0.25, -pi/2);  % S0->R0变换
    T_S0_to_L0 = dh_matrix(0, pi/2, 0.25, pi/2);    % S0->L0变换
    
    % 2. 创建机械臂对象
    right_arm = create_human_robot('right');
    left_arm = create_human_robot('left');
    
    % 3. 定义关节角度
    % q_right = [0, pi/2, 0, pi/2, 0, -pi/2, 0];  % 右臂默认姿态
    % q_left = [0, 0, 0, 0, 0, 0, 0];             % 左臂目标姿态
    right_pts = get_link_points(right_arm, q_right, T_S0_to_R0);
    left_pts = get_link_points(left_arm, q_left, T_S0_to_L0);
    plot_arm_structure(right_pts, 'b', 'Right');
    plot_arm_structure(left_pts, 'r', 'Left');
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
    
    d2 = 0.2153;    % 肩部到肘部的距离
    d4 = 0.2163;    % 肘部到腕部的距离
    d6 = 0.1206;    % 腕部到末端的距离
    torso_height = 0.1299; % 躯干高度 (本地基座偏移)
    
    %L = Link.empty(7);
    
    if strcmp(side, 'right')
        % 右臂 DH 参数 (Modified)
        L(1) = Link('revolute', 'd', 0, 'a', 0, 'alpha', 0, 'offset', 0, 'modified');
        L(2) = Link('revolute', 'd', 0, 'a', 0, 'alpha', -pi/2, 'offset', -pi/2, 'modified');
        L(3) = Link('revolute', 'd', d2, 'a', 0, 'alpha', pi/2, 'offset', pi/2, 'modified');
        L(4) = Link('revolute', 'd', 0, 'a', 0, 'alpha', pi/2, 'offset', 0, 'modified');
        L(5) = Link('revolute', 'd', d4, 'a', 0, 'alpha', -pi/2, 'offset', 0, 'modified');
        L(6) = Link('revolute', 'd', 0, 'a', 0, 'alpha', pi/2, 'offset', 0, 'modified');
        L(7) = Link('revolute', 'd', d6, 'a', 0, 'alpha', -pi/2, 'offset', 0, 'modified');
        
    elseif strcmp(side, 'left')
        % 左臂 DH 参数 (镜像对称)
        L(1) = Link('revolute', 'd', 0, 'a', 0, 'alpha', 0, 'offset', 0, 'modified');
        L(2) = Link('revolute', 'd', 0, 'a', 0, 'alpha', pi/2, 'offset', pi/2, 'modified');
        L(3) = Link('revolute', 'd', d2, 'a', 0, 'alpha', -pi/2, 'offset', -pi/2, 'modified');
        L(4) = Link('revolute', 'd', 0, 'a', 0, 'alpha', -pi/2, 'offset', 0, 'modified');
        L(5) = Link('revolute', 'd', d4, 'a', 0, 'alpha', pi/2, 'offset', 0, 'modified');
        L(6) = Link('revolute', 'd', 0, 'a', 0, 'alpha', -pi/2, 'offset', 0, 'modified');
        L(7) = Link('revolute', 'd', d6, 'a', 0, 'alpha', pi/2, 'offset', 0, 'modified');
    else
        error('无效的机械臂侧边标识，必须为 ''right'' 或 ''left''');
    end
    
    % 设置关节限位
    for i = 1:7
        L(i).qlim = [-pi, pi];
    end
    
    % 设置本地基座偏移 (躯干高度)
    base_offset = [1, 0, 0, 0;
                   0, 1, 0, 0;
                   0, 0, 1, torso_height;  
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
function plot_arm_structure(link_points, color_spec, label_prefix)
    hold on;
    
    % 1. 绘制连杆 (这个需要显示在图例中，所以保持原样)
    plot3(link_points(:,1), link_points(:,2), link_points(:,3), ...
          [color_spec '-'], 'LineWidth', 5, 'Marker', 'none', 'DisplayName', [label_prefix ' Arm']);
    
    % 2. 绘制关节 (这些不需要在图例中显示)
    num_points = size(link_points, 1);
    for i = 1:num_points
        if i == 1
            ms = 12; lw = 2; fc = 'k'; 
        elseif i <= 4
            ms = 10; lw = 1.5; fc = color_spec;
        else
            ms = 8; lw = 1; fc = color_spec; 
        end
        
        % 【修改处】添加 'HandleVisibility', 'off'
        plot3(link_points(i,1), link_points(i,2), link_points(i,3), ...
              [color_spec 'o'], 'MarkerSize', ms, 'MarkerFaceColor', fc, 'LineWidth', lw, ...
              'HandleVisibility', 'off'); 
    end
    
    % 3. 绘制末端执行器 (通常也不需要单独显示，或者您可以给它一个特定的名字)
    % 【修改处】添加 'HandleVisibility', 'off' 以免产生额外的 data 标签
    plot3(link_points(end,1), link_points(end,2), link_points(end,3), ...
          [color_spec 's'], 'MarkerSize', 14, 'MarkerFaceColor', 'y', 'LineWidth', 2, ...
          'HandleVisibility', 'off'); 
end
function plot_coordinate_frame(origin_pos, axes_vectors, color_spec, labels)
    % PLOT_COORDINATE_FRAME 绘制坐标系原点和三个轴向箭头
    %
    %   输入:
    %       origin_pos  : 1x3 原点坐标 [x,y,z]
    %       axes_vectors: 3x3 矩阵，每行是一个轴的方向向量 [dx, dy, dz] (已考虑旋转)
    %       color_spec  : 颜色字符
    %       labels      : 1x3 单元格数组 {'X', 'Y', 'Z'} 用于标注
    
    hold on;
    
    % 绘制原点
    % 【修改处】隐藏图例句柄
    plot3(origin_pos(1), origin_pos(2), origin_pos(3), ...
          [color_spec 'o'], 'MarkerSize', 3, 'MarkerFaceColor', color_spec, 'LineWidth', 1.5, ...
          'HandleVisibility', 'off');
    
    axis_names = {'X', 'Y', 'Z'};
    for i = 1:3
        % 绘制箭头
        % 【修改处】隐藏图例句柄
        quiver3(origin_pos(1), origin_pos(2), origin_pos(3), ...
                axes_vectors(i,1), axes_vectors(i,2), axes_vectors(i,3), ...
                color_spec, 'LineWidth', 1.5, 'MaxHeadSize', 0.5, ...
                'HandleVisibility', 'off');
        
        % 添加文本标签 (text 对象默认不会进入 legend，所以不用改)
        text_pos = origin_pos + axes_vectors(i,:);
        text(text_pos(1), text_pos(2), text_pos(3), ...
             [labels{i} '_' axis_names{i}], 'FontSize', 10, 'Color', color_spec);
    end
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

function [collision_flag, collision_link] = collision_detect_cylinder(robot, q, obstacle_C, obstacle_D, r_obstacle, T_base_to_S0)
    % COLLISION_DETECT_CYLINDER 圆柱形障碍物碰撞检测
    %
    %   输入:
    %       robot         : SerialLink 对象
    %       q             : 关节角度向量 (1x7 或 7x1)
    %       obstacle_C    : 1x3 圆柱中心线起点
    %       obstacle_D    : 1x3 圆柱中心线终点
    %       r_obstacle    : 圆柱半径
    %       T_base_to_S0  : 机械臂基座到全局坐标系的变换矩阵
    %   输出:
    %       collision_flag: 逻辑值，是否碰撞
    %       collision_link: 碰撞的连杆索引列表
    
    collision_flag = false;
    collision_link = [];
    
    % 各连杆包络圆柱体半径
    link_radius = [0.05, 0.05, 0.05, 0.04, 0.04, 0.03, 0.03];
    
    % 安全裕度
    safety_margin = 0.02;
    
    % 获取连杆端点坐标
    link_points = get_link_points(robot, q, T_base_to_S0);
    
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

function [collision_flag, collision_link] = collision_detect_cuboid(robot, q, exp_obs_vertices, T_base_to_S0)
    % COLLISION_DETECT_CUBOID 长方体障碍物碰撞检测
    %
    %   输入:
    %       robot           : SerialLink 对象
    %       q               : 关节角度向量 (1x7 或 7x1)
    %       exp_obs_vertices: 8x3 扩展长方体顶点坐标矩阵
    %       T_base_to_S0    : 机械臂基座到全局坐标系的变换矩阵
    %   输出:
    %       collision_flag  : 逻辑值，是否碰撞
    %       collision_link  : 碰撞的连杆索引列表
    
    collision_flag = false;
    collision_link = [];
    link_points = get_link_points(robot, q, T_base_to_S0);
    
    % 定义扩展障碍物的6个平面（每个平面4个顶点）
    obs_faces = [
        1,2,3,4;   % 底面（z最小）
        5,6,7,8;   % 顶面（z最大）
        1,2,6,5;   % 前面（y最小）
        3,4,8,7;   % 后面（y最大）
        1,4,8,5;   % 左面（x最小）
        2,3,7,6    % 右面（x最大）
    ];
    
    % 遍历每个连杆
    for i = 1:7
        A = link_points(i, :);    % 连杆起点
        B = link_points(i+1, :);  % 连杆终点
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
            collision_link = [collision_link, i];
        end
    end
end
function [collision_flag, collision_pair, min_dist] = collision_detect_arm_arm(left_pts, right_pts, collision_threshold)
    % 优化后的左右机械臂碰撞检测（基于最小距离）
    % 新增：collision_threshold - 碰撞阈值（如0.01m，适配机械臂连杆物理半径）
    if nargin < 3
        collision_threshold = 0.03; % 默认阈值：1cm
    end

    collision_flag = false;
    collision_pair = [];
    min_dist = inf; % 初始化最小距离为无穷大

    % 遍历所有连杆对
    for left_idx = 1:7
        A1 = left_pts(left_idx, :);
        B1 = left_pts(left_idx+1, :);
        
        for right_idx = 1:7
            A2 = right_pts(right_idx, :);
            B2 = right_pts(right_idx+1, :);

            % 计算当前连杆对的最小距离
            dist = line_min_distance(A1, B1, A2, B2);
            
            % 更新全局最小距离
            if dist < min_dist
                min_dist = dist;
            end

            % 判断是否碰撞（距离小于阈值）
            if dist < collision_threshold
                collision_flag = true;
                collision_pair = [left_idx, right_idx];
                return; % 检测到碰撞立即返回
            end
        end
    end
end
function animation_simulate_full_collision(left_arm, right_arm, q_left_range, q_right_range, T_S0_to_L0, T_S0_to_R0, save_video, filename, fps)
    % ANIMATION_SIMULATE_FULL_COLLISION 整合机械臂-身体、机械臂-机械臂碰撞检测的动画（修复strjoin错误版）
    %   核心修复：解决strjoin输入类型错误，实时输出碰撞连杆信息
    %   输入:
    %       left_arm/right_arm : 左右机械臂SerialLink对象
    %       q_left_range/q_right_range : 左右臂关节轨迹矩阵 (Tx7)
    %       T_S0_to_L0/T_S0_to_R0 : 左右臂基座变换矩阵
    %       save_video/filename/fps : 视频保存参数

    % 参数默认值
    if nargin < 8, save_video = false; end
    if nargin < 9, filename = 'full_collision_animation.mp4'; end
    if nargin < 10, fps = 10; end

    steps = size(q_left_range, 1);
    if size(q_right_range, 1) ~= steps
        error('左右臂轨迹步数必须一致！');
    end

    % 创建绘图窗口
    fig = figure('Position', [100, 100, 1200, 800], 'Color', 'white');
    hold on; grid on; axis equal;
    xlabel('X (m)', 'FontSize', 12, 'FontWeight', 'bold');
    ylabel('Y (m)', 'FontSize', 12, 'FontWeight', 'bold');
    zlabel('Z (m)', 'FontSize', 12, 'FontWeight', 'bold');
    title('机械臂-身体/机械臂-机械臂碰撞检测动画', 'FontSize', 14, 'FontWeight', 'bold');
    view(75, 45); rotate3d on;
    xlim([-1.0, 1.0]); ylim([-1.0, 1.0]); zlim([-1.5, 1.0]);

    % 1. 绘制固定人体躯干（获取躯干顶点用于碰撞检测）
    body_vertices = draw_human_body_with_vertices();

    % 初始化视频录制
    if save_video
        video_writer = VideoWriter(filename, 'MPEG-4');
        video_writer.FrameRate = fps;
        video_writer.Quality = 95;
        open(video_writer);
    end

    % 句柄管理
    arm_handles = [];
    highlight_handles = [];
    collision_record = struct('arm_body', false(steps,1), 'arm_arm', false(steps,1));
    collision_detail = cell(steps, 1);

    % 遍历轨迹步数
    for step = 1:steps
        % % 清除上一帧绘制（避免画面重叠）
        % if ~isempty(arm_handles), delete(arm_handles); arm_handles = []; end
        % if ~isempty(highlight_handles), delete(highlight_handles); highlight_handles = []; end

        % 2. 获取当前帧关节角度和连杆坐标
        q_left = q_left_range(step, :)';
        q_right = q_right_range(step, :)';
        left_pts = get_link_points(left_arm, q_left, T_S0_to_L0);
        right_pts = get_link_points(right_arm, q_right, T_S0_to_R0);

        % 3. 绘制当前帧机械臂
        h_left = plot_arm_structure_fixed(left_pts, 'r', 'Left');
        h_right = plot_arm_structure_fixed(right_pts, 'b', 'Right');
        arm_handles = [arm_handles, h_left, h_right];
        drawnow;

        % 4. 碰撞检测
        % 4.1 左臂-身体碰撞
        [collision_arm_body_left, left_link] = collision_detect_cuboid(left_arm, q_left, body_vertices, T_S0_to_L0);
        % 4.2 右臂-身体碰撞
        [collision_arm_body_right, right_link] = collision_detect_cuboid(right_arm, q_right, body_vertices, T_S0_to_R0);
        collision_arm_body = collision_arm_body_left || collision_arm_body_right;
        % 4.3 左右臂碰撞
        [collision_arm_arm, arm_pair] = collision_detect_arm_arm(left_pts, right_pts);

        % 5. 记录碰撞状态
        collision_record.arm_body(step) = collision_arm_body;
        collision_record.arm_arm(step) = collision_arm_arm;
        collision_detail{step} = struct('left_body', left_link, 'right_body', right_link, 'arm_pair', arm_pair);

        % ========== 修复核心：改用元胞数组存储碰撞信息，避免strjoin类型错误 ==========
        collision_info = {};  % 初始化为元胞数组（关键修复）
        % 输出机械臂-身体碰撞连杆
        if collision_arm_body
            if ~isempty(left_link)
                collision_info{end+1} = sprintf('左臂碰身体连杆: %s', mat2str(left_link));
            end
            if ~isempty(right_link)
                collision_info{end+1} = sprintf('右臂碰身体连杆: %s', mat2str(right_link));
            end
        end
        % 输出机械臂-机械臂碰撞连杆
        if collision_arm_arm && ~isempty(arm_pair)
            collision_info{end+1} = sprintf('左右臂碰撞连杆对: [左臂%d, 右臂%d]', arm_pair(1), arm_pair(2));
        end
        % 统一打印（格式与参考函数一致）
        if ~isempty(collision_info)
            fprintf('步数 %d: 检测到碰撞！%s\n', step, strjoin(collision_info, '；'));
        end

        % 6. 碰撞高亮
        title_str = sprintf('Step %d/%d', step, steps);
        if collision_arm_body
            title_str = [title_str, ' - 机械臂-身体碰撞!'];
            % 高亮左臂碰撞连杆
            if ~isempty(left_link)
                for idx = 1:length(left_link)
                    h = plot3([left_pts(left_link(idx),1), left_pts(left_link(idx)+1,1)], ...
                             [left_pts(left_link(idx),2), left_pts(left_link(idx)+1,2)], ...
                             [left_pts(left_link(idx),3), left_pts(left_link(idx)+1,3)], ...
                             'm-', 'LineWidth', 8, 'HandleVisibility', 'off');  % 品红色高亮
                    highlight_handles = [highlight_handles, h];
                end
            end
            % 高亮右臂碰撞连杆
            if ~isempty(right_link)
                for idx = 1:length(right_link)
                    h = plot3([right_pts(right_link(idx),1), right_pts(right_link(idx)+1,1)], ...
                             [right_pts(right_link(idx),2), right_pts(right_link(idx)+1,2)], ...
                             [right_pts(right_link(idx),3), right_pts(right_link(idx)+1,3)], ...
                             'm-', 'LineWidth', 8, 'HandleVisibility', 'off');
                    highlight_handles = [highlight_handles, h];
                end
            end
        end
        if collision_arm_arm
            title_str = [title_str, ' - 机械臂-机械臂碰撞!'];
            % 高亮碰撞的连杆对
            h1 = plot3([left_pts(arm_pair(1),1), left_pts(arm_pair(1)+1,1)], ...
                     [left_pts(arm_pair(1),2), left_pts(arm_pair(1)+1,2)], ...
                     [left_pts(arm_pair(1),3), left_pts(arm_pair(1)+1,3)], ...
                     'y-', 'LineWidth', 8, 'HandleVisibility', 'off');  % 黑色高亮
            h2 = plot3([right_pts(arm_pair(2),1), right_pts(arm_pair(2)+1,1)], ...
                     [right_pts(arm_pair(2),2), right_pts(arm_pair(2)+1,2)], ...
                     [right_pts(arm_pair(2),3), right_pts(arm_pair(2)+1,3)], ...
                     'y-', 'LineWidth', 8, 'HandleVisibility', 'off');
            highlight_handles = [highlight_handles, h1, h2];
        end

        % 更新标题颜色
        if collision_arm_body || collision_arm_arm
            title(title_str, 'Color', [1, 0, 0], 'FontSize', 14, 'FontWeight', 'bold');
        else
            title(title_str, 'Color', [0, 0, 1], 'FontSize', 14, 'FontWeight', 'bold');
        end

        % 录制视频帧
        if save_video
            frame = getframe(fig);
            writeVideo(video_writer, frame);
        end

        pause(0.05);
    end

    % 收尾
    if save_video
        close(video_writer);
        fprintf('完整碰撞动画已保存至: %s\n', filename);
    end

    % 输出碰撞统计（优化格式，更清晰）
    fprintf('\n===== 碰撞统计 =====\n');
    fprintf('总步数: %d\n', steps);
    fprintf('机械臂-身体碰撞步数: %d\n', sum(collision_record.arm_body));
    fprintf('机械臂-机械臂碰撞步数: %d\n', sum(collision_record.arm_arm));
    fprintf('总碰撞步数: %d\n', sum(collision_record.arm_body | collision_record.arm_arm));
    fprintf('=====================\n');
end

% 配套：绘制身体并返回顶点的函数
function body_vertices = draw_human_body_with_vertices()
    % DRAW_HUMAN_BODY_WITH_VERTICES 绘制人体躯干并返回顶点矩阵
    body_width = 0.2;  % X方向宽度
    body_depth = 0.5;  % Y方向厚度
    body_height = -0.5; % Z方向高度
    body_x0 = -body_width/2;
    body_y0 = -body_depth/2;
    body_z0 = 0;
    
    % 生成躯干顶点
    body_vertices = generate_cuboid_vertices(body_x0, body_y0, body_z0, body_width, body_depth, body_height);
    % 绘制躯干
    draw_cuboid_with_faces(body_vertices, [0.5, 0.5, 0.5], 0.7);
    % 绘制基座
    plot3([0 0], [0.25   0.25+0.1299], [0 0], 'k', 'LineWidth', 3);
    plot3([0 0], [-0.25 -0.25-0.1299], [0 0], 'k', 'LineWidth', 3);
end

function animation_simulate_collision_cylinder(robot, q_range, T_base_to_S0, obstacle_C, obstacle_D, r_obstacle, save_video, filename, fps)
    % ANIMATION_SIMULATE_COLLISION_CYLINDER 播放圆柱形障碍物碰撞检测动画（修复版）
    %   核心修复：使用collision_detect_cylinder函数、保留碰撞高亮、优化句柄管理
    %
    %   输入:
    %       robot         : SerialLink 对象
    %       q_range       : Tx7 关节轨迹矩阵 (T为步数)
    %       T_base_to_S0  : 机械臂基座到全局坐标系的变换矩阵
    %       obstacle_C    : 1x3 圆柱中心线起点
    %       obstacle_D    : 1x3 圆柱中心线终点
    %       r_obstacle    : 圆柱半径
    %       save_video    : 逻辑值，是否保存视频
    %       filename      : 视频文件名 (当save_video=true时)
    %       fps           : 帧率 (当save_video=true时)

    % 参数默认值
    if nargin < 8, save_video = false; end
    if nargin < 9, filename = 'collision_animation.mp4'; end
    if nargin < 10, fps = 10; end

    steps = size(q_range, 1);
    fig = figure('Position', [100, 100, 1200, 800], 'Color', 'white');
    hold on; grid on; axis equal;
    xlabel('X (m)', 'FontSize', 12, 'FontWeight', 'bold');
    ylabel('Y (m)', 'FontSize', 12, 'FontWeight', 'bold');
    zlabel('Z (m)', 'FontSize', 12, 'FontWeight', 'bold');
    title('碰撞检测动画', 'FontSize', 14, 'FontWeight', 'bold');
    view(135, 30); rotate3d on;
    xlim([-1.0, 1.0]); ylim([-1.0, 1.0]); zlim([-1.5, 1.0]);
    
    q_right = [0, pi/2, 0, pi/2, 0, -pi/2, 0];  % 右臂默认姿态
    q_left = [0, 0, 0, 0, 0, 0, 0];             % 左臂目标姿态
    draw_human_body(q_left,q_right);
    % 绘制固定障碍物
    draw_obstacle_cylinder(obstacle_C, obstacle_D, r_obstacle, [0.8, 0.3, 0.3], 0.6);

    % 初始化视频录制
    if save_video
        video_writer = VideoWriter(filename, 'MPEG-4');
        video_writer.FrameRate = fps;
        video_writer.Quality = 95;
        open(video_writer);
    end

    % 初始化变量：全局碰撞记录、高亮句柄（区分"当前帧机械臂"和"碰撞高亮"）
    collision_record = zeros(steps, 1);
    collision_links_record = cell(steps, 1);
    global_highlight_handles = [];  % 保存所有碰撞高亮句柄（持续显示）
    arm_plot_handles = [];          % 保存当前帧机械臂绘制句柄（每帧刷新）

    % 遍历关节轨迹
    for step = 1:steps
        q = q_range(step, :)';
        
        % ========== 1. 调用统一的碰撞检测函数 ==========
        [collision_flag, collision_link] = collision_detect_cylinder(...
            robot, q, obstacle_C, obstacle_D, r_obstacle, T_base_to_S0);
        collision_record(step) = collision_flag;
        collision_links_record{step} = collision_link;

        % % ========== 2. 清除上一帧的机械臂绘制（保留碰撞高亮） ==========
        % if ~isempty(arm_plot_handles)
        %     delete(arm_plot_handles);
        %     arm_plot_handles = [];
        % end

        % ========== 3. 绘制当前帧机械臂（蓝色基础色） ==========
        link_points = get_link_points(robot, q, T_base_to_S0);
        arm_h = plot_arm_structure_fixed(link_points, 'b', 'Arm');  % 自定义绘制函数（返回句柄）
        arm_plot_handles = [arm_plot_handles, arm_h];
        drawnow;

        % ========== 4. 碰撞高亮：新增碰撞连杆的红色高亮（持续保留） ==========
        if collision_flag && ~isempty(collision_link)
            fprintf('步数 %d: 检测到碰撞！碰撞连杆: %s\n', step, mat2str(collision_link));
            for i = 1:length(collision_link)
                link_idx = collision_link(i);
                if link_idx >= 1 && link_idx <= 7
                    % 绘制红色加粗的碰撞连杆（持续显示）
                    h_highlight = plot3(...
                        [link_points(link_idx,1), link_points(link_idx+1,1)], ...
                        [link_points(link_idx,2), link_points(link_idx+1,2)], ...
                        [link_points(link_idx,3), link_points(link_idx+1,3)], ...
                        'r-', 'LineWidth', 8, 'HandleVisibility', 'off');
                    global_highlight_handles = [global_highlight_handles, h_highlight];
                end
            end
        end

        % ========== 5. 更新标题（碰撞时红色，无碰撞时蓝色） ==========
        title_str = sprintf('Step %d/%d', step, steps);
        if collision_flag
            title_str = [title_str, ' - COLLISION!'];
            title(title_str, 'Color', [1, 0, 0], 'FontSize', 14, 'FontWeight', 'bold');
        else
            title(title_str, 'Color', [0, 0, 1], 'FontSize', 14, 'FontWeight', 'bold');
        end

        % ========== 6. 录制视频帧 ==========
        if save_video
            frame = getframe(fig);
            writeVideo(video_writer, frame);
        end

        pause(0.05);  % 控制动画速度
    end

    % ========== 收尾：关闭视频写入、输出统计 ==========
    if save_video
        close(video_writer);
        fprintf('动画已保存至: %s\n', filename);
    end
    fprintf('总步数: %d, 碰撞步数: %d\n', steps, sum(collision_record));
end

% 配套：返回绘制句柄的机械臂绘制函数（原plot_arm_structure改造）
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
function animation_simulate_collision_cuboid(robot, q_range, T_base_to_S0, exp_obs_vertices, save_video, filename, fps)
    % ANIMATION_SIMULATE_COLLISION_CUBOID 长方体障碍物碰撞检测动画（修复版）
    %   核心修复：调用collision_detect_cuboid、保留碰撞高亮、优化句柄管理
    %
    %   输入:
    %       robot           : SerialLink 对象
    %       q_range         : Tx7 关节轨迹矩阵 (T为步数)
    %       T_base_to_S0    : 机械臂基座到全局坐标系的变换矩阵
    %       exp_obs_vertices: 8x3 扩展长方体顶点坐标矩阵
    %       save_video      : 逻辑值，是否保存视频（默认false）
    %       filename        : 视频文件名（默认'collision_animation.mp4'）
    %       fps             : 帧率（默认10）

    % ========== 修正参数默认值（核心修复：nargin判断错误） ==========
    if nargin < 5, save_video = false; end    % 第5个参数：save_video
    if nargin < 6, filename = 'collision_animation.mp4'; end  % 第6个参数：filename
    if nargin < 7, fps = 10; end             % 第7个参数：fps

    steps = size(q_range, 1);
    
    % 创建绘图窗口
    fig = figure('Position', [100, 100, 1200, 800], 'Color', 'white');
    hold on; grid on; axis equal;
    xlabel('X (m)', 'FontSize', 12, 'FontWeight', 'bold');
    ylabel('Y (m)', 'FontSize', 12, 'FontWeight', 'bold');
    zlabel('Z (m)', 'FontSize', 12, 'FontWeight', 'bold');
    title('长方体障碍物碰撞检测动画', 'FontSize', 14, 'FontWeight', 'bold');
    view(75, 30); rotate3d on;
    xlim([-1.0, 1.0]); ylim([-1.0, 1.0]); zlim([-1.5, 1.0]);

    % 绘制固定长方体障碍物
    q_right = [0, pi/2, 0, pi/2, 0, -pi/2, 0];  % 右臂默认姿态
    q_left = [0, 0, 0, 0, 0, 0, 0];             % 左臂目标姿态
    draw_human_body(q_left,q_right);
    draw_cuboid_with_faces(exp_obs_vertices, [0.8, 0.3, 0.3], 0.4);

    % 初始化视频录制
    if save_video
        video_writer = VideoWriter(filename, 'MPEG-4');
        video_writer.FrameRate = fps;
        video_writer.Quality = 95;
        open(video_writer);
    end

    % ========== 句柄管理（核心修复：分离机械臂和碰撞高亮） ==========
    collision_record = zeros(steps, 1);       % 碰撞状态记录
    collision_links_record = cell(steps, 1);  % 碰撞连杆记录
    arm_plot_handles = [];                    % 当前帧机械臂绘制句柄（每帧刷新）
    global_highlight_handles = [];            % 全局碰撞高亮句柄（持续保留）

    % 遍历关节轨迹
    for step = 1:steps
        q = q_range(step, :)';
        
        % ========== 1. 调用统一的长方体碰撞检测函数（移除重复代码） ==========
        [collision_flag, collision_link] = collision_detect_cuboid(...
            robot, q, exp_obs_vertices, T_base_to_S0);
        collision_record(step) = collision_flag;
        collision_links_record{step} = collision_link;

        % % ========== 2. 清除上一帧的机械臂绘制（仅清除基础臂，保留高亮） ==========
        % if ~isempty(arm_plot_handles)
        %     delete(arm_plot_handles);
        %     arm_plot_handles = [];
        % end

        % ========== 3. 绘制当前帧机械臂（蓝色基础色） ==========
        link_points = get_link_points(robot, q, T_base_to_S0);
        arm_h = plot_arm_structure_fixed(link_points, 'b', 'Arm');  % 返回绘制句柄
        arm_plot_handles = [arm_plot_handles, arm_h];
        drawnow;

        % ========== 4. 碰撞高亮：新增碰撞连杆的红色高亮（持续保留） ==========
        if collision_flag && ~isempty(collision_link)
            fprintf('步数 %d: 检测到碰撞！碰撞连杆: %s\n', step, mat2str(collision_link));
            for i = 1:length(collision_link)
                link_idx = collision_link(i);
                if link_idx >= 1 && link_idx <= 7
                    % 绘制红色加粗的碰撞连杆（持续显示，不随帧清除）
                    h_highlight = plot3(...
                        [link_points(link_idx,1), link_points(link_idx+1,1)], ...
                        [link_points(link_idx,2), link_points(link_idx+1,2)], ...
                        [link_points(link_idx,3), link_points(link_idx+1,3)], ...
                        'r-', 'LineWidth', 8, 'HandleVisibility', 'off');
                    global_highlight_handles = [global_highlight_handles, h_highlight];
                end
            end
        end

        % ========== 5. 更新标题（碰撞时红色，无碰撞时蓝色） ==========
        title_str = sprintf('Step %d/%d', step, steps);
        if collision_flag
            title_str = [title_str, ' - COLLISION!'];
            title(title_str, 'Color', [1, 0, 0], 'FontSize', 14, 'FontWeight', 'bold');
        else
            title(title_str, 'Color', [0, 0, 1], 'FontSize', 14, 'FontWeight', 'bold');
        end

        % ========== 6. 录制视频帧 ==========
        if save_video
            frame = getframe(fig);
            writeVideo(video_writer, frame);
        end

        pause(0.05);  % 控制动画速度
    end

    % ========== 收尾：关闭视频、输出统计 ==========
    if save_video
        close(video_writer);
        fprintf('长方体碰撞动画已保存至: %s\n', filename);
    end
    fprintf('总步数: %d, 碰撞步数: %d\n', steps, sum(collision_record));
end

% --- 内部辅助函数 (由碰撞检测函数调用) ---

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
    v1 = p2 - p1; v2 = p3 - p1;
    a = v1(2)*v2(3) - v1(3)*v2(2);
    b = v1(3)*v2(1) - v1(1)*v2(3);
    c = v1(1)*v2(2) - v1(2)*v2(1);
    d = -(a*p1(1) + b*p1(2) + c*p1(3));
end

function [intersect_pt, t] = line_plane_intersection(A, B, a, b, c, d)
    vec_AB = B - A;
    denominator = a*vec_AB(1) + b*vec_AB(2) + c*vec_AB(3);
    if abs(denominator) < 1e-6
        intersect_pt = []; t = []; return;
    end
    t = -(a*A(1) + b*A(2) + c*A(3) + d) / denominator;
    intersect_pt = A + t*vec_AB;
end

% function clear_handles(handles)
%     % CLEAR_HANDLES 清除图形句柄
%     for i = 1:length(handles)
%         if ishandle(handles(i))
%             delete(handles(i));
%         end
%     end
% end