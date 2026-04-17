% 七轴机械臂长方体包络碰撞检测仿真（支持动画导出）
clear; clc; close all;

%% 1. 参数设置
SAVE_ANIMATION = true;            % 设置为true导出动画
ANIMATION_FPS = 15;               % 动画帧率
ANIMATION_FILENAME = 'robotic_arm_collision_detection.mp4'; % 动画文件名
STEPS = 50;                       % 仿真步数

%% 2. 机械臂初始化
right_arm = create_human_robot('right');
q_init_right = [0, 0, 0, 0, 0, 0, 0];

% 创建运动轨迹
q_range_right = zeros(STEPS, 7);
q_range_right(:, 2) = linspace(0, pi/2, STEPS)';      % 肩部外展
q_range_right(:, 4) = linspace(0, pi/2, STEPS)';      % 肘部屈伸
q_range_right(:, 6) = linspace(0, -pi/2, STEPS)';     % 腕部屈伸

%% 3. 障碍物设置
obs_x0 = 0.0; obs_y0 = 0.0; obs_z0 = 0.25;      % 调整障碍物位置
obs_Lx = 0.15; obs_Ly = 0.2; obs_Lz = 0.25;
link_radius = 0.05;

obs_vertices = generate_cuboid_vertices(obs_x0, obs_y0, obs_z0, obs_Lx, obs_Ly, obs_Lz);
exp_obs_vertices = expand_cuboid(obs_vertices, link_radius);

%% 4. 动画录制初始化
if SAVE_ANIMATION
    fprintf('初始化动画录制...\n');
    video_writer = VideoWriter(ANIMATION_FILENAME, 'MPEG-4');
    video_writer.FrameRate = ANIMATION_FPS;
    video_writer.Quality = 90;
    open(video_writer);
end

%% 5. 仿真可视化设置
fig = figure('Position', [100, 100, 1400, 600], 'Color', 'white', 'Name', '机械臂碰撞检测仿真');

% 左子图：3D场景
subplot(1,2,1); 
hold on; grid on; axis equal;
xlabel('X坐标(m)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Y坐标(m)', 'FontSize', 11, 'FontWeight', 'bold');
zlabel('Z坐标(m)', 'FontSize', 11, 'FontWeight', 'bold');
title('七轴机械臂长方体包络碰撞检测仿真', 'FontSize', 12, 'FontWeight', 'bold');

% 设置视角
view(-135, 25);
rotate3d on;

% 设置坐标轴范围
xlim([-0.6, 0.5]); ylim([-0.6, 0.5]); zlim([0, 1.2]);

% 添加光照
% light('Position', [1, -1, 1], 'Style', 'infinite');
% lighting gouraud;
% material([0.5, 0.6, 0.3, 2, 0.5]);

% 绘制障碍物（原始+扩展）
draw_cuboid_with_faces(obs_vertices, [0.3, 0.8, 0.3], 0.3);  % 绿色：原始
draw_cuboid_with_faces(exp_obs_vertices, [0.8, 0.3, 0.3], 0.4);  % 红色：扩展

% 绘制基座
plot3([0 0], [0 0], [0 0.1299], 'k', 'LineWidth', 3);

% 初始化机械臂
[right_arm_plot, joint_handles] = draw_robot_enhanced(right_arm, q_init_right, 'b');

% 右子图：碰撞状态记录
subplot(1,2,2); 
hold on; grid on;
xlabel('运动步数', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('碰撞状态', 'FontSize', 11, 'FontWeight', 'bold');
title('碰撞状态记录 (0=无碰撞, 1=碰撞)', 'FontSize', 12, 'FontWeight', 'bold');

right_collision_rec = zeros(STEPS, 1);
step_axis = 1:STEPS;
right_plot = plot(step_axis(1), right_collision_rec(1), 'b-s', ...
    'LineWidth', 2, 'MarkerSize', 8, 'MarkerFaceColor', 'b');

% 碰撞标记
collision_markers = plot(NaN, NaN, 'ro', 'MarkerSize', 10, ...
    'MarkerFaceColor', 'r', 'Visible', 'off');

legend({'右臂碰撞状态', '碰撞时刻'}, 'Location', 'best', 'FontSize', 10);
ylim([-0.2, 1.2]);
xlim([1, STEPS]);

% 统计信息文本
stats_text = text(STEPS*0.7, 0.9, '', 'FontSize', 10, 'FontWeight', 'bold');

%% 6. 动态仿真循环
fprintf('开始碰撞检测仿真...\n');

% 存储高亮对象和碰撞信息
highlight_handles = [];
collision_steps = [];
collision_details = {};  % 存储碰撞详细信息

for step = 1:STEPS
    q_right = q_range_right(step, :)';
    
    % 删除之前的高亮对象
    % if ~isempty(highlight_handles)
    %     delete(highlight_handles(ishandle(highlight_handles)));
    %     highlight_handles = [];
    % end
    
    % 碰撞检测
    [right_collision, right_link] = cuboid_collision_detect(right_arm, q_right, exp_obs_vertices);
    right_collision_rec(step) = right_collision;
    
    % 记录碰撞信息
    if right_collision && ~isempty(right_link)
        collision_steps = [collision_steps, step];
        collision_details{end+1} = struct(...
            'step', step, ...
            'links', right_link);
    end
    
    % 获取连杆端点并更新显示
    link_points = get_link_points(right_arm, q_right);
    update_robot_plot_enhanced(right_arm_plot, joint_handles, link_points, 'b');
    
    % 高亮碰撞连杆
    if right_collision && ~isempty(right_link)
        fprintf('步数 %d: 碰撞在连杆 %s\n', step, mat2str(right_link));
        
        % 使用彩虹色高亮不同连杆
        colors = hsv(length(right_link));
        for i = 1:length(right_link)
            link_idx = right_link(i);
            if link_idx >= 1 && link_idx <= 7
                % 绘制加粗连杆
                h1 = plot3([link_points(link_idx,1), link_points(link_idx+1,1)], ...
                          [link_points(link_idx,2), link_points(link_idx+1,2)], ...
                          [link_points(link_idx,3), link_points(link_idx+1,3)], ...
                          'Color', colors(i,:), 'LineWidth', 5, 'LineStyle', '-');
                
                % % 在碰撞点添加标记
                % mid_point = (link_points(link_idx,:) + link_points(link_idx+1,:)) / 2;
                % h2 = plot3(mid_point(1), mid_point(2), mid_point(3), ...
                %           'pentagram', 'Color', colors(i,:), 'MarkerSize', 20, ...
                %           'MarkerFaceColor', colors(i,:));
                
                highlight_handles = [highlight_handles, h1];
            end
        end
    end
    
    % 更新碰撞状态图
    set(right_plot, 'XData', step_axis(1:step), 'YData', right_collision_rec(1:step));
    
    % 更新碰撞标记
    if ~isempty(collision_steps)
        set(collision_markers, 'XData', collision_steps, ...
                               'YData', ones(size(collision_steps)), ...
                               'Visible', 'on');
    end
    
    % 更新统计信息
    collision_count = sum(right_collision_rec(1:step));
    collision_rate = 100 * collision_count / step;
    set(stats_text, 'String', sprintf('碰撞次数: %d\n碰撞率: %.1f%%', ...
        collision_count, collision_rate));
    
    % 更新3D场景标题
    subplot(1,2,1);
    title_str = sprintf('机械臂碰撞检测 (步数: %d/%d)', step, STEPS);
    if right_collision
        title_str = [title_str, ' - 碰撞!'];
        title(title_str, 'FontSize', 12, 'FontWeight', 'bold', 'Color', 'r');
    else
        title(title_str, 'FontSize', 12, 'FontWeight', 'bold', 'Color', 'b');
    end
    
    % 强制绘制并捕获帧
    drawnow;
    
    % 录制动画帧
    if SAVE_ANIMATION
        frame = getframe(fig);
        writeVideo(video_writer, frame);
    end
    
    pause(0.05);
end

%% 7. 完成动画录制
if SAVE_ANIMATION
    close(video_writer);
    fprintf('动画已保存至: %s\n', ANIMATION_FILENAME);
end

%% 8. 显示最终统计
fprintf('\n========== 仿真统计结果 ==========\n');
fprintf('总步数: %d\n', STEPS);
fprintf('碰撞次数: %d\n', sum(right_collision_rec));
fprintf('碰撞率: %.2f%%\n', 100*sum(right_collision_rec)/STEPS);

% if ~isempty(collision_details)
%     fprintf('\n碰撞详细信息:\n');
%     fprintf('步数 | 碰撞连杆 | 交点位置\n');
%     fprintf('-----|-----------|------------\n');
%     for i = 1:length(collision_details)
%         info = collision_details{i};
%         fprintf('%4d | %9s | 详见日志\n', info.step, mat2str(info.links));
%     end
% end

% %% 9. 保存数据和报告
% save_simulation_data(right_collision_rec, q_range_right, STEPS, ...
%     obs_vertices, exp_obs_vertices, collision_details);

%% 10. 核心函数定义
% 
% % 10.2 点在凸多边形内判定（改进版）
% function flag = point_in_convex_polygon(pt, polygon_vertices)
%     % 使用向量叉积法判断点是否在凸多边形内
%     n_vertices = size(polygon_vertices, 1);
%     cross_products = zeros(1, n_vertices);
% 
%     for i = 1:n_vertices
%         % 当前边向量
%         v1 = polygon_vertices(mod(i, n_vertices) + 1, :) - polygon_vertices(i, :);
%         % 点到当前顶点向量
%         v2 = pt - polygon_vertices(i, :);
% 
%         % 计算叉积（垂直于平面的分量）
%         cross_vec = cross(v1, v2);
%         cross_products(i) = cross_vec(3);  % 假设多边形在xy平面
%     end
% 
%     % 如果所有叉积同号，则点在多边形内
%     flag = all(cross_products >= -1e-6) || all(cross_products <= 1e-6);
% end
% % 10.1 增强的碰撞检测函数（返回详细信息）
% function [collision_flag, collision_link, collision_info] = enhanced_collision_detect(robot, q, exp_obs_vertices)
%     collision_flag = false;
%     collision_link = [];
%     collision_info = [];
% 
%     link_points = get_link_points(robot, q);
% 
%     % 障碍物的6个平面定义
%     obs_faces = [
%         1,2,3,4;   % 底面（z最小）
%         5,6,7,8;   % 顶面（z最大）
%         1,2,6,5;   % 前面（y最小）
%         3,4,8,7;   % 后面（y最大）
%         1,4,8,5;   % 左面（x最小）
%         2,3,7,6    % 右面（x最大）
%     ];
% 
%     % 遍历每个连杆
%     for i = 1:7
%         A = link_points(i, :);
%         B = link_points(i+1, :);
%         link_collision = false;
%         intersection_details = [];
% 
%         % 遍历障碍物的6个平面
%         for f = 1:6
%             face_vertices = exp_obs_vertices(obs_faces(f,:), :);
%             [a, b, c, d] = plane_equation(face_vertices(1,:), face_vertices(2,:), face_vertices(3,:));
%             [pt, t] = line_plane_intersection(A, B, a, b, c, d);
% 
%             % 检查交点是否有效
%             if ~isempty(pt) && t >= 0 && t <= 1
%                 if point_in_convex_polygon(pt, face_vertices)
%                     link_collision = true;
% 
%                     % 记录碰撞详细信息
%                     intersection_details = struct(...
%                         'link', i, ...
%                         'face', f, ...
%                         'intersection_point', pt, ...
%                         'parameter_t', t, ...
%                         'plane_normal', [a, b, c], ...
%                         'plane_constant', d);
% 
%                     break;  % 找到一个碰撞即可退出
%                 end
%             end
%         end
% 
%         if link_collision
%             collision_flag = true;
%             collision_link = [collision_link, i];
%             collision_info = [collision_info, intersection_details];
%         end
%     end
% end
% 3.5 判断点是否在平面矩形内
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
% 3.7 长方体包络碰撞检测核心函数
function [collision_flag, collision_link] = cuboid_collision_detect(robot, q, exp_obs_vertices)
    collision_flag = false;
    collision_link = [];
    link_points = get_link_points(robot, q);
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


% 10.3 绘制带面的长方体
function draw_cuboid_with_faces(vertices, color, alpha)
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
              'FaceLighting', 'gouraud', 'EdgeLighting', 'flat');
    end
end

% 10.4 绘制增强版机械臂
function [link_plot, joint_handles] = draw_robot_enhanced(robot, q, color)
    link_points = get_link_points(robot, q);
    
    % 绘制连杆
    link_plot = plot3(link_points(:,1), link_points(:,2), link_points(:,3), ...
                      [color '-'], 'LineWidth', 5, 'Marker', 'none');
    
    % 绘制关节
    joint_handles = gobjects(size(link_points,1), 1);
    for i = 1:size(link_points,1)
        if i == 1
            joint_handles(i) = plot3(link_points(i,1), link_points(i,2), link_points(i,3), ...
                                    'ko', 'MarkerSize', 12, 'MarkerFaceColor', 'k', 'LineWidth', 2);
        elseif i <= 4
            joint_handles(i) = plot3(link_points(i,1), link_points(i,2), link_points(i,3), ...
                                    [color 'o'], 'MarkerSize', 10, 'MarkerFaceColor', color, 'LineWidth', 1.5);
        else
            joint_handles(i) = plot3(link_points(i,1), link_points(i,2), link_points(i,3), ...
                                    [color 'o'], 'MarkerSize', 8, 'MarkerFaceColor', color, 'LineWidth', 1);
        end
    end
    
    % 末端执行器
    plot3(link_points(end,1), link_points(end,2), link_points(end,3), ...
          'ks', 'MarkerSize', 14, 'MarkerFaceColor', 'y', 'LineWidth', 2);
end

% 10.5 更新机械臂姿态
function update_robot_plot_enhanced(link_plot, joint_handles, link_points, ~)
    set(link_plot, 'XData', link_points(:,1), ...
                   'YData', link_points(:,2), ...
                   'ZData', link_points(:,3));
    
    for i = 1:length(joint_handles)
        set(joint_handles(i), 'XData', link_points(i,1), ...
                              'YData', link_points(i,2), ...
                              'ZData', link_points(i,3));
    end
end
% 
% % 10.6 保存仿真数据函数
% function save_simulation_data(collision_rec, ~, steps, ...
%                              obs_verts, exp_obs_verts, collision_details)
% 
%     timestamp = datetime("now", 'yyyy-mm-dd_HH-MM-SS');
% 
%     % % 保存MAT数据
%     % data_filename = sprintf('collision_simulation_data_%s.mat', timestamp);
%     % save(data_filename, 'collision_rec', 'q_trajectory', 'steps', ...
%     %      'obs_verts', 'exp_obs_verts', 'collision_details');
%     % fprintf('仿真数据已保存至: %s\n', data_filename);
% 
%     % 生成报告
%     report_filename = sprintf('collision_report_%s.txt', timestamp);
%     fid = fopen(report_filename, 'w');
% 
%     fprintf(fid, '===== 机械臂碰撞检测仿真报告 =====\n');
%     fprintf(fid, '生成时间: %s\n\n', datetime("now"));
% 
%     fprintf(fid, '1. 仿真参数\n');
%     fprintf(fid, '   总步数: %d\n', steps);
%     fprintf(fid, '   碰撞次数: %d\n', sum(collision_rec));
%     fprintf(fid, '   碰撞率: %.2f%%\n\n', 100*sum(collision_rec)/steps);
% 
%     fprintf(fid, '2. 障碍物参数\n');
%     fprintf(fid, '   原始尺寸: %.3f × %.3f × %.3f\n', ...
%         obs_verts(2,1)-obs_verts(1,1), ...
%         obs_verts(3,2)-obs_verts(1,2), ...
%         obs_verts(5,3)-obs_verts(1,3));
%     fprintf(fid, '   扩展半径: 0.05m\n');
%     fprintf(fid, '   扩展后尺寸: %.3f × %.3f × %.3f\n\n', ...
%         exp_obs_verts(2,1)-exp_obs_verts(1,1), ...
%         exp_obs_verts(3,2)-exp_obs_verts(1,2), ...
%         exp_obs_verts(5,3)-exp_obs_verts(1,3));
% 
%     if ~isempty(collision_details)
%         fprintf(fid, '3. 碰撞详细信息\n');
%         fprintf(fid, '   步数 | 连杆 | \n');
%         fprintf(fid, '   -----|------|\n');
% 
%         for i = 1:length(collision_details)
%             info = collision_details{i};
%             fprintf(fid, '   %4d | %4d  | \n', ...
%                 info.step, info.links);%, info.info
%         end
%     end
% 
%     fprintf(fid, '\n4. 碰撞检测算法\n');
%     fprintf(fid, '   方法: 基于直线-平面相交检测\n');
%     fprintf(fid, '   原理: 检测机械臂各连杆与障碍物各面的相交情况\n');
%     fprintf(fid, '   判断条件: 交点在线段内且在矩形面内\n');
% 
%     fclose(fid);
%     fprintf('仿真报告已保存至: %s\n', report_filename);
% end

% 10.7 其他辅助函数（与之前相同）
function robot = create_human_robot(~)
    d2 = 0.2153; d4 = 0.2163; d6 = 0.1206; torso_height = 0.1299;
    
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
    
    base_offset = transl(0, 0, torso_height);
    robot = SerialLink(L, 'name', 'Right Arm');
    robot.base = base_offset;
end

function vertices = generate_cuboid_vertices(x0, y0, z0, Lx, Ly, Lz)
    vertices = [
        x0, y0, z0; x0+Lx, y0, z0; x0+Lx, y0+Ly, z0; x0, y0+Ly, z0;
        x0, y0, z0+Lz; x0+Lx, y0, z0+Lz; x0+Lx, y0+Ly, z0+Lz; x0, y0+Ly, z0+Lz];
end

function exp_vertices = expand_cuboid(vertices, r)
    x_min = min(vertices(:,1)); x_max = max(vertices(:,1));
    y_min = min(vertices(:,2)); y_max = max(vertices(:,2));
    z_min = min(vertices(:,3)); z_max = max(vertices(:,3));
    exp_vertices = generate_cuboid_vertices(x_min-r, y_min-r, z_min-r,...
        (x_max-x_min)+2*r, (y_max-y_min)+2*r, (z_max-z_min)+2*r);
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

function link_points = get_link_points(robot, q)
    link_points = zeros(8, 3);
    T_prev = robot.base.T;
    link_points(1, :) = T_prev(1:3, 4)';
    for i = 1:7
        T_i = robot.links(i).A(q(i));
        T_prev = T_prev * T_i.T;
        link_points(i+1, :) = T_prev(1:3, 4)';
    end
end