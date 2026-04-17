L(1) = Link('revolute', 'd', 0, 'a', 0, 'alpha', 0, 'offset', 0,'modified');
L(2) = Link('revolute', 'd', 0, 'a', 0, 'alpha', -pi/2, 'offset', -pi/2,'modified');
L(3) = Link('revolute', 'd', 0.2153, 'a', 0, 'alpha', pi/2, 'offset', pi/2,'modified');
L(4) = Link('revolute', 'd', 0, 'a', 0, 'alpha', pi/2, 'offset', 0,'modified');
L(5) = Link('revolute', 'd', 0.2163, 'a', 0, 'alpha', -pi/2, 'offset', 0,'modified');
L(6) = Link('revolute', 'd', 0, 'a', 0, 'alpha', pi/2, 'offset', 0,'modified');
L(7) = Link('revolute', 'd', 0.1206, 'a', 0, 'alpha', -pi/2, 'offset', 0,'modified');

% 创建串联机械臂对象
seven_dof = SerialLink(L, 'name', '7-dof');

% 设置机械臂基坐标位置（根据需要调整）
seven_dof.base = transl(0, 0, 0.1299);

% 定义起点和终点
init_pose = transl(-0.5522, 0, 0.1299) * trotx(-90) * troty(-90);
target_pose = transl(0.0, -0.216, 0.466) * trotz(90);

% 创建时间向量(0到2秒，51个点)
t=linspace(0,2,51);

% 使用我们自己的五次多项式插值函数生成轨迹
%Traj = my_quintic_traj(qi, qt, t);
%Traj = my_quintic_traj(P1, P2, t);
% 方法1: 使用Robotics Toolbox内置的ctraj函数
%T = ctraj(init_pose, target_pose, length(t));

% 方法2: 使用自定义插值函数
T = homogeneous_quintic_traj(init_pose, target_pose, t);

% 使用逆运动学求解关节角度
Qtraj = seven_dof.ikunc(T);


figure(2);
%seven_dof.plot(Qtraj,'trail','b');
seven_dof.plot(Qtraj,'view', [-150,25],'workspace', [-0.5, 0.5, -0.5, 0.5, -0.5, 0.7],'trail','b','movie','trail.gif');
function T = homogeneous_quintic_traj(T0, Tf, t_samples)
    % 计算轨迹时间
    tf = t_samples(end);
    num_points = length(t_samples);
    
    % 提取初始和终止位置
    p0 = transl(T0);
    pf = transl(Tf);
    
    % 提取初始和终止旋转矩阵并转换为四元数
    R0 = T0(1:3, 1:3);
    Rf = Tf(1:3, 1:3);
    q0 = rotm2quat(R0); % MATLAB内置函数，如果没有可以使用自定义的rotm2quat实现
    qf = rotm2quat(Rf);
    
    % 确保走最短路径（四元数可以表示相同旋转的两种方式）
    if dot(q0, qf) < 0
        qf = -qf;
    end
    
    % 初始化轨迹矩阵
    T = zeros(4, 4, num_points);
    
    % 五次多项式系数 - 位置
    a0_p = p0;
    a1_p = zeros(3,1);
    a2_p = zeros(3,1);
    a3_p = 10*(pf-p0)/(tf^3);
    a4_p = -15*(pf-p0)/(tf^4);
    a5_p = 6*(pf-p0)/(tf^5);
    
    % 计算每个时间点的变换矩阵
    for i = 1:num_points
        t = t_samples(i);
        t2 = t^2;
        t3 = t^3;
        t4 = t^4;
        t5 = t^5;
        
        % 计算位置
        p = a0_p + a1_p*t + a2_p*t2 + a3_p*t3 + a4_p*t4 + a5_p*t5;
        
        % 计算归一化时间参数（0到1之间）
        s = t/tf;
        
        % 使用SLERP插值计算当前姿态的四元数
        q = quaternion_slerp(q0, qf, s);
        
        % 将四元数转换回旋转矩阵
        R = quat2rotm(q); % MATLAB内置函数，如果没有可以使用自定义的quat2rotm实现
        
        % 构建变换矩阵
        T(:,:,i) = [R, p; 0 0 0 1];
    end
end

function q = quaternion_slerp(q1, q2, t)
    % 四元数的球面线性插值(SLERP)
    % q1, q2: 四元数，格式为[w x y z]
    % t: 插值参数，范围[0,1]
    % 返回: 插值后的四元数
    
    % 计算四元数之间的夹角余弦
    cosTheta = dot(q1, q2);
    
    % 确保走最短路径
    if cosTheta < 0
        q1 = -q1;
        cosTheta = -cosTheta;
    end
    
    % 如果两个四元数非常接近，使用线性插值
    if cosTheta > 0.9995
        q = (1-t)*q1 + t*q2;
        q = q / norm(q); % 归一化
        return;
    end
    
    % 计算夹角
    theta0 = acos(cosTheta);
    theta = theta0 * t;
    
    % 计算插值系数
    s0 = cos(theta) - cosTheta * sin(theta) / sin(theta0);
    s1 = sin(theta) / sin(theta0);
    
    % 执行球面插值
    q = s0*q1 + s1*q2;
    
    % 归一化结果
    q = q / norm(q);
end

function q = rotm2quat(R)
    % 旋转矩阵转四元数
    % R: 3x3旋转矩阵
    % 返回: 四元数，格式为[w x y z]
    
    trace = R(1,1) + R(2,2) + R(3,3);
    
    if trace > 0
        s = 0.5 / sqrt(trace + 1.0);
        w = 0.25 / s;
        x = (R(3,2) - R(2,3)) * s;
        y = (R(1,3) - R(3,1)) * s;
        z = (R(2,1) - R(1,2)) * s;
    else
        if R(1,1) > R(2,2) && R(1,1) > R(3,3)
            s = 2.0 * sqrt(1.0 + R(1,1) - R(2,2) - R(3,3));
            w = (R(3,2) - R(2,3)) / s;
            x = 0.25 * s;
            y = (R(1,2) + R(2,1)) / s;
            z = (R(1,3) + R(3,1)) / s;
        elseif R(2,2) > R(3,3)
            s = 2.0 * sqrt(1.0 + R(2,2) - R(1,1) - R(3,3));
            w = (R(1,3) - R(3,1)) / s;
            x = (R(1,2) + R(2,1)) / s;
            y = 0.25 * s;
            z = (R(2,3) + R(3,2)) / s;
        else
            s = 2.0 * sqrt(1.0 + R(3,3) - R(1,1) - R(2,2));
            w = (R(2,1) - R(1,2)) / s;
            x = (R(1,3) + R(3,1)) / s;
            y = (R(2,3) + R(3,2)) / s;
            z = 0.25 * s;
        end
    end
    
    q = [w, x, y, z];
end

function R = quat2rotm(q)
    % 四元数转旋转矩阵
    % q: 四元数，格式为[w x y z]
    % 返回: 3x3旋转矩阵
    
    % 归一化四元数
    q = q / norm(q);
    
    w = q(1);
    x = q(2);
    y = q(3);
    z = q(4);
    
    % 计算旋转矩阵元素
    xx = x * x;
    xy = x * y;
    xz = x * z;
    xw = x * w;
    
    yy = y * y;
    yz = y * z;
    yw = y * w;
    
    zz = z * z;
    zw = z * w;
    
    R = zeros(3,3);
    R(1,1) = 1 - 2 * (yy + zz);
    R(1,2) = 2 * (xy - zw);
    R(1,3) = 2 * (xz + yw);
    
    R(2,1) = 2 * (xy + zw);
    R(2,2) = 1 - 2 * (xx + zz);
    R(2,3) = 2 * (yz - xw);
    
    R(3,1) = 2 * (xz - yw);
    R(3,2) = 2 * (yz + xw);
    R(3,3) = 1 - 2 * (xx + yy);
end