function generate_workspace_scatter()
    % GENERATE_WORKSPACE_SCATTER_SIMPLE 生成双机械臂理论工作空间散点图（无碰撞检测）
    % 迭代次数
    N_ITER = 5000;
    
    fprintf('开始生成双机械臂理论工作空间散点图 (迭代 %d 次)...\n', N_ITER);

    % ================= 1. 初始化设置 =================
    % 创建机械臂模型
    right_arm = create_human_robot('right');
    left_arm  = create_human_robot('left');
    body_verts=human_body_vertices();
    obstacles=[];
    obstacles(end+1).type = 'cuboid-body';
    obstacles(end).params.vertices = body_verts;
    obstacles(end).params.color = [0.5, 0.5, 0.5];
    obstacles(end).params.alpha = 0.6;

    T_Shoulder_to_Global_Right = dh_matrix(0, -pi/2, 0.0698, -pi/2);  % S0->R0变换
                                  
    T_Shoulder_to_Global_Left  = dh_matrix(0, pi/2, 0.0698, pi/2);    % S0->L0变换

    % ================= 2. 数据存储预分配 =================
    valid_left_pts = zeros(N_ITER, 3);
    valid_right_pts = zeros(N_ITER, 3);
    valid_count = 0;
    
    % 关节角度限制 (示例，根据你的机器人实际限制调整)
    % 7 自由度机械臂，范围设为 [-pi, pi] 或更小的合理范围
    qlim = [ -2.5, 2.5;  -1.5, 1.5;  -2.5, 2.5;  -1.5, 1.5;  -2.5, 2.5;  -1.5, 1.5;  -2.5, 2.5]'; 

    % ================= 3. 主循环迭代 (纯随机采样) =================
    tic;
    for i = 1:N_ITER
        % 3.1 生成随机关节角度
        q_left_rand = qlim(1,:) + (qlim(2,:) - qlim(1,:)) .* rand(1, 7);
        q_right_rand = qlim(1,:) + (qlim(2,:) - qlim(1,:)) .* rand(1, 7);

        % 3.2 计算正运动学 (FK)
        % 右臂：局部 FK -> 全局变换
        T_right_local = right_arm.fkine(q_right_rand); % 返回 SE3 对象
        % 注意：Robotics Toolbox 的 fkine 返回的是 SE3 对象，需要 .T 获取矩阵
        T_right_global = T_Shoulder_to_Global_Right * T_right_local.T;

        % 左臂：局部 FK -> 全局变换
        T_left_local = left_arm.fkine(q_left_rand);
        T_left_global = T_Shoulder_to_Global_Left * T_left_local.T;

        % 3.3 提取末端坐标 (x, y, z)
        valid_count = valid_count + 1; % 既然不检测碰撞，所有点都有效

        valid_right_pts(valid_count, :) = T_right_global(1:3, 4)';
        valid_left_pts(valid_count, :) = T_left_global(1:3, 4)';

        % 进度显示
        if mod(i, 1000) == 0
            fprintf('进度: %d/%d\n', i, N_ITER);
        end
    end

    toc;
    
    fprintf('迭代完成。总点数: %d\n', valid_count);

    % ================= 4. 可视化绘图 =================
    q_right = [0, 0, 0, 0, 0, 0, 0];  % 右臂默认姿态
    q_left = [0, 0, 0, 0, 0, 0, 0];             % 左臂目标姿态
    
    % 4. 设置绘图环境
    setup_plot_environment('双机械臂统一坐标系可视化');
    
    
    % 5. 计算连杆点并绘制机械臂、绘制身体模型
    draw_human_body(q_left,q_right);
    % draw_obstacles(obstacles);
    % 绘制散点
    % 红色：左臂，蓝色：右臂
    scatter3(valid_left_pts(:,1), valid_left_pts(:,2), valid_left_pts(:,3), 10, 'r', 'filled', 'MarkerFaceAlpha', 0.4, 'DisplayName', 'Left Arm');
    scatter3(valid_right_pts(:,1), valid_right_pts(:,2), valid_right_pts(:,3), 10, 'b', 'filled', 'MarkerFaceAlpha', 0.4, 'DisplayName', 'Right Arm');
    
    % 绘制基座参考点 (与变换矩阵一致)
    % plot3(0, 0.25, 0, 'ko', 'MarkerSize', 10, 'MarkerFaceColor', 'k', 'DisplayName', 'Right Base');
    % plot3(0, -0.25, 0, 'ko', 'MarkerSize', 10, 'MarkerFaceColor', 'k', 'DisplayName', 'Left Base');
    % 
    % 添加坐标轴原点
    plot3(0,0,0, 'k+', 'MarkerSize', 10, 'LineWidth', 2,'HandleVisibility', 'off');
    
    legend('Location', 'bestoutside');
    
    % 自动调整坐标轴范围以适应点云，并留一点余量
    all_x = [valid_left_pts(:,1); valid_right_pts(:,1)];
    all_y = [valid_left_pts(:,2); valid_right_pts(:,2)];
    all_z = [valid_left_pts(:,3); valid_right_pts(:,3)];
    
    margin = 0.1;
    xlim([min(all_x)-margin, max(all_x)+margin]);
    ylim([min(all_y)-margin, max(all_y)+margin]);
    zlim([min(all_z)-margin, max(all_z)+margin]);
    
    drawnow;
    fprintf('绘图完成。\n');
end

% --- 以下是依赖函数 (如果已存在可忽略) ---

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
            % 可以在这里继续添加其他障碍物类型的绘制逻辑
            % case 'sphere'
            %     draw_sphere(obs.params.center, obs.params.radius, obs.params.color, obs.params.alpha);
            otherwise
                warning('未知障碍物类型: %s, 跳过绘制。', obs.type);
        end
    end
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
function exp_vertices = human_body_vertices()
    % DRAW_HUMAN_BODY_WITH_VERTICES 绘制人体躯干并返回顶点矩阵
    body_width = 0.2;  % X方向宽度
    body_depth = 0.5;  % Y方向厚度
    body_height = -0.5; % Z方向高度
    body_x0 = -body_width/2;
    body_y0 = -body_depth/2;
    body_z0 = 0;
    r=0.05;
    % 生成躯干顶点
    body_vertices = generate_cuboid_vertices(body_x0, body_y0, body_z0, body_width, body_depth, body_height);
    exp_vertices = expand_cuboid(body_vertices, r);
end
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
% function exp_vertices = expand_cuboid(vertices, r)
%     % EXPAND_CUBOID 向外扩展长方体顶点（基于指定半径）
%     %
%     %   输入:
%     %       vertices   : 8x3 原始长方体顶点坐标矩阵（每行对应一个顶点的[x,y,z]）
%     %       r          : 标量，长方体向外扩展的半径（单位：m，正数表示向外扩展）
%     %   输出:
%     %       exp_vertices: 8x3 扩展后的长方体顶点坐标矩阵
%     % 计算原始长方体的边界
%     x_min = min(vertices(:,1)); x_max = max(vertices(:,1));
%     y_min = min(vertices(:,2)); y_max = max(vertices(:,2));
%     z_min = min(vertices(:,3)); z_max = max(vertices(:,3));
% 
%     % 生成扩展后的长方体顶点（扩展后长度=原长度+2r）
%     exp_vertices = generate_cuboid_vertices(x_min-r, y_min-r, z_min-r,...
%         (x_max-x_min)+2*r, (y_max-y_min)+2*r, (z_max-z_min)+2*r);
% end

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
    lefth=plot_arm_structure_fixed(left_pts, 'r', 'Left');
end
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