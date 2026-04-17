

% 使用示例
q_values = [-30*pi/180, 90*pi/180,60*pi/180, 90*pi/180, 45*pi/180,-30*pi/180,60*pi/180];
J = compute_jacobian_matlab(q_values);

% 验证：计算末端位姿
syms q1 q2 q3 q4 q5 q6 q7;
T01 = [cos(q1) -sin(q1) 0 0;
       sin(q1) cos(q1) 0 0;
       0 0 1 0.13665;
       0 0 0 1];

% 关节2 (α=-π/2, a=0, d=0, θ=-π/2+q2)
T12 = [sin(q2) cos(q2) 0 0;
       0 0 1 0;
       cos(q2) -sin(q2) 0 0;
       0 0 0 1];

% 关节3 (α=π/2, a=0, d=0.18105, θ=π/2+q3)
T23 = [-sin(q3) -cos(q3) 0 0;
       0 0 -1 -0.21095;
       cos(q3) -sin(q3) 0 0;
       0 0 0 1];

% 关节4 (α=π/2, a=0, d=0, θ=q4)
T34 = [cos(q4) -sin(q4) 0 0;
       0 0 -1 0;
       sin(q4) cos(q4) 0 0;
       0 0 0 1];

% 关节5 (α=-π/2, a=0, d=0.2163, θ=q5)
T45 = [cos(q5) -sin(q5) 0 0;
       0 0 1 0.18105;
       -sin(q5) -cos(q5) 0 0;
       0 0 0 1];

% 关节6 (α=π/2, a=0, d=0, θ=q6)
T56 = [cos(q6) -sin(q6) 0 0;
       0 0 -1 0;
       sin(q6) cos(q6) 0 0;
       0 0 0 1];

% 关节7 (α=-π/2, a=0, d=0.12555, θ=q7)
T67 = [cos(q7) -sin(q7) 0 0;
       0 0 1 0.12555;
       -sin(q7) -cos(q7) 0 0;
       0 0 0 1];


T07 = T01 * T12 * T23 * T34 * T45 * T56 * T67;
T07_numeric = double(subs(T07, [q1, q2, q3, q4, q5, q6, q7], q_values));

fprintf('末端执行器位置:\n');
disp(T07_numeric(1:3, 4)');
function J = compute_jacobian_matlab(q)
    % 计算7自由度机械臂的雅可比矩阵
    % 输入: q - 7x1 关节角度向量
    
    % 预分配存储空间
    joint_positions = zeros(7, 3);
    joint_axes = zeros(7, 3);
    
    % 初始变换矩阵
    T = eye(4);
    
    % 计算各关节的位置和轴向
    for i = 1:7
        % 根据你的DH参数计算变换矩阵
        Ti = compute_transform_DH(i, q(i));
        T = T * Ti;
        
        % 存储第i个关节的位置
        joint_positions(i, :) = T(1:3, 4)';
        
        % 存储第i个关节的z轴方向（旋转轴）
        joint_axes(i, :) = T(1:3, 3)';  % z轴方向向量
    end
    
    % 末端执行器位置
    end_position = T(1:3, 4)';
    
    % 初始化雅可比矩阵 (6x7)
    J = zeros(6, 7);
    
    % 计算雅可比矩阵
    for i = 1:7
        % 从关节i到末端的向量
        r = end_position - joint_positions(i, :);
        
        % 线速度部分: Jv = zi × (pe - pi)
        J(1:3, i) = cross(joint_axes(i, :)', r);
        
        % 角速度部分: Jw = zi
        J(4:6, i) = joint_axes(i, :)';
    end
    
    fprintf('雅可比矩阵 J (6x7):\n');
    disp(J);
end

function Ti = compute_transform_DH(link_num, qi)
    % 根据DH参数计算单个关节的变换矩阵
    % 基于你提供的DH参数
    
    switch link_num
        case 1
            % 关节1 (α=0, a=0, d=0.13665, θ=q1)
            alpha = 0;
            a = 0;
            d = 0.13665;
            theta = qi;
        case 2
            % 关节2 (α=-π/2, a=0, d=0, θ=-π/2+q2)
            alpha = -pi/2;
            a = 0;
            d = 0;
            theta = -pi/2 + qi;
        case 3
            % 关节3 (α=π/2, a=0, d=0.18105, θ=π/2+q3)
            alpha = pi/2;
            a = 0;
            d = 0.21095;
            theta = pi/2 + qi;
        case 4
            % 关节4 (α=π/2, a=0, d=0, θ=q4)
            alpha = pi/2;
            a = 0;
            d = 0;
            theta = qi;
        case 5
            % 关节5 (α=-π/2, a=0, d=0.2163, θ=q5)
            alpha = -pi/2;
            a = 0;
            d = 0.18105;
            theta = qi;
        case 6
            % 关节6 (α=π/2, a=0, d=0, θ=q6)
            alpha = pi/2;
            a = 0;
            d = 0;
            theta = qi;
        case 7
            % 关节7 (α=-π/2, a=0, d=0.12555, θ=q7)
            alpha = -pi/2;
            a = 0;
            d = 0.12555;
            theta = qi;
    end
    
    % DH变换矩阵
    Ti = [cos(theta), -sin(theta), 0, a;
          cos(alpha)*sin(theta), cos(alpha)*cos(theta), -sin(alpha), -d*sin(alpha);
          sin(alpha)*sin(theta), sin(alpha)*cos(theta), cos(alpha), d*cos(alpha);
          0, 0, 0, 1];
end