% 计算并可视化七自由度机械臂可操作度

% 使用已有的DH参数和机械臂模型
% 创建7自由度机械臂的DH参数模型
% 定义各连杆参数
L(1) = Link('revolute', 'd', 0, 'a', 0, 'alpha', 0, 'offset', 0, 'modified');
L(2) = Link('revolute', 'd', 0, 'a', 0, 'alpha', -pi/2, 'offset', -pi/2, 'modified');
L(3) = Link('revolute', 'd', 0.2153, 'a', 0, 'alpha', pi/2, 'offset', pi/2, 'modified');
L(4) = Link('revolute', 'd', 0, 'a', 0, 'alpha', pi/2, 'offset', 0, 'modified');
L(5) = Link('revolute', 'd', 0.2163, 'a', 0, 'alpha', -pi/2, 'offset', 0, 'modified');
L(6) = Link('revolute', 'd', 0, 'a', 0, 'alpha', pi/2, 'offset', 0, 'modified');
L(7) = Link('revolute', 'd', 0.1206, 'a', 0, 'alpha', -pi/2, 'offset', 0, 'modified');

% 设置关节限制
L(1).qlim = [-pi pi];
L(2).qlim = [-pi pi];
L(3).qlim = [-pi pi];
L(4).qlim = [-pi pi];
L(5).qlim = [-pi pi];
L(6).qlim = [-pi pi];
L(7).qlim = [-pi pi];

% 创建串联机械臂对象
seven_dof = SerialLink(L, 'name', '7-dof');

% 设置机械臂基坐标位置
seven_dof.base = transl(0, 0, 0.1299);

% 显示机械臂结构和DH参数
disp('机械臂DH参数表：');
seven_dof.display();
% 修改工作空间点生成，增加可操作度计算
num = 30000; % 减少点数以提高性能
P = zeros(num, 3); % 位置数据
manipulability = zeros(num, 1); % 存储可操作度值

% 找出可操作度最大值用于归一化
max_manip = 0;

for i = 1:num
    % 生成随机关节角度
    q1 = L(1).qlim(1) + rand() * (L(1).qlim(2) - L(1).qlim(1));
    q2 = L(2).qlim(1) + rand() * (L(2).qlim(2) - L(2).qlim(1));
    q3 = L(3).qlim(1) + rand() * (L(3).qlim(2) - L(3).qlim(1));
    q4 = L(4).qlim(1) + rand() * (L(4).qlim(2) - L(4).qlim(1));
    q5 = L(5).qlim(1) + rand() * (L(5).qlim(2) - L(5).qlim(1));
    q6 = L(6).qlim(1) + rand() * (L(6).qlim(2) - L(6).qlim(1));
    q7 = L(7).qlim(1) + rand() * (L(7).qlim(2) - L(7).qlim(1));
    
    q = [q1 q2 q3 q4 q5 q6 q7];
    
    % 计算正向运动学
    T = seven_dof.fkine(q);
    
    % 提取位置
    P(i, :) = transl(T)';
    
    % 计算雅可比矩阵
    J = seven_dof.jacob0(q);
    
    % 计算可操作度 O(θ) = √(det(J(θ)J^T(θ)))
    % 可以只使用位置雅可比矩阵(前3行)或完整雅可比矩阵
    Jv = J(1:3,:); % 位置雅可比矩阵
    manipulability(i) = sqrt(det(Jv*Jv'));
    
    % 更新最大可操作度
    if manipulability(i) > max_manip
        max_manip = manipulability(i);
    end
end

% 归一化可操作度到0-1范围
normalized_manip = manipulability / max_manip;

% 绘制工作空间，颜色表示可操作度
figure;
scatter3(P(:, 1), P(:, 2), P(:, 3), 5, normalized_manip, 'filled');
colormap jet;
colorbar;
clim([0 1]); % 设置颜色范围从0到1
title('七自由度机械臂工作空间可操作度分析');
xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');
axis equal;
grid on;
daspect([1 1 1]);
view([45 30]);

% 添加机械臂模型到图中
hold on;
seven_dof.plot([0 0 0 0 0 0 0], 'noname', 'noshadow', 'notiles');
hold off;

% 添加切片视图以查看内部结构
figure;
slice_z = 0.3; % 在Z=0.3平面切片
idx = abs(P(:,3) - slice_z) < 0.02; % 选择接近该平面的点
scatter(P(idx,1), P(idx,2), 20, normalized_manip(idx), 'filled');
colormap jet;
colorbar;
title(['可操作度分布 (Z = ', num2str(slice_z), ' m)']);
xlabel('X (m)');
ylabel('Y (m)');
axis equal;
grid on;