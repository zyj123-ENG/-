function stats = six_axis_workspace_sim(output_dir)
% SIX_AXIS_WORKSPACE_SIM 柑橘采摘机器人真实工业六轴机械臂可达空间仿真
% 坐标定义（整车地面参考系，单位 mm）：
%   X轴：沿车身纵向，车头（夹爪采摘端）为 -X，车尾（果箱端）为 +X
%   Y轴：沿车身横向，右侧为 +Y，左侧为 -Y（车轮外缘宽约 ±260 mm）
%   Z轴：竖直向上，平路地面 Z = 0 mm
%
% 六轴构型（全部提取自 SolidWorks 总装 STEP 实测轴承与电机轴线）：
%   J1: 基座回转轴 (DM4340 + 链轮 + 交叉滚子轴承)
%   J2: 大臂俯仰轴 (双 DM8009P 并联 + 60-71-5 交叉滚子轴承, 大臂长 344.9 mm)
%   J3: 肘部俯仰轴 (DM4340 + 35-46-5 交叉滚子轴承)
%   J4: 小臂滚转轴 (DM4310 + MT1233-S12 过孔滑环, 原动画脚本漏绑轴, 小臂总长 344.8 mm)
%   J5: 腕部俯仰轴 (MG5010-i10 + S5M150 同步带传动)
%   J6: 末端旋扭轴 (MG4005E-i10 直驱旋扭, 腕心至夹持果心距 123.3 mm)

if nargin < 1
    output_dir = pwd;
end
if ~isfolder(output_dir)
    mkdir(output_dir);
end

% 零位各关节中心（整车地面坐标系, mm）
C = [
   -137.66,   0.00, 300.00;   % J1 基座回转中心
   -136.99,  46.00, 363.72;   % J2 大臂肩轴中心
    148.61,  41.50, 557.08;   % J3 肘部俯仰中心
     77.90,  -5.50, 581.10;   % J4 小臂滚转中心 (DM4310 + 滑环)
   -183.20,  -5.45, 650.84;   % J5 腕部俯仰中心
   -195.13,  -6.92, 649.56    % J6 末端旋扭中心
];

% 零位各关节单位方向轴
A = [
    0.01033,  0.00000,  0.99995;  % J1 竖直回转
    0.00000,  1.00000,  0.00000;  % J2 横向俯仰
    0.00000,  1.00000,  0.00000;  % J3 横向俯仰
   -0.96615,  0.00000,  0.25799;  % J4 沿小臂轴向滚转
   -0.08600,  0.94300, -0.32200;  % J5 腕部俯仰
    0.98700,  0.12600,  0.10500   % J6 末端自转
];
for i = 1:6
    A(i,:) = A(i,:) / norm(A(i,:));
end

p_grip0 = [-297.20, -48.50, 632.70]; % 零位夹爪果心坐标 (mm)

% 关节物理角度范围 (deg)
q_min = [-170, -86, -70, -170, -100, -180];
q_max = [ 189,  35,  90,  170,   95,  180];

N = 80000;
rng(2026);
Q = q_min + rand(N, 6) .* (q_max - q_min);

pts = zeros(N, 3);
valid = true(N, 1);

% 车体与果箱防碰撞简化包络盒 (mm)
% 车架底盘区: X in [-270, 260], Y in [-260, 260], Z in [0, 295]
% 后部果箱区: X in [145, 415], Y in [-115, 115], Z in [120, 460]
for k = 1:N
    R = eye(3);
    t = [0; 0; 0];
    elbow_pt = C(3,:).';
    wrist_pt = C(5,:).';
    for j = 1:6
        Rj = axang_rot(A(j,:), deg2rad(Q(k,j)));
        cj = C(j,:).';
        t = t + R * (cj - Rj * cj);
        R = R * Rj;
        if j == 2
            elbow_pt = R * C(3,:).' + t;
        elseif j == 4
            wrist_pt = R * C(5,:).' + t;
        end
    end
    p_tcp = R * p_grip0.' + t;
    pts(k,:) = p_tcp.';

    % 地面碰撞与车体/果箱自碰撞剔除
    if p_tcp(3) < 60 || elbow_pt(3) < 180 || wrist_pt(3) < 120
        valid(k) = false;
    elseif (p_tcp(1) > -270 && p_tcp(1) < 260 && abs(p_tcp(2)) < 260 && p_tcp(3) < 305)
        valid(k) = false;
    elseif (p_tcp(1) > 140 && p_tcp(1) < 420 && abs(p_tcp(2)) < 120 && p_tcp(3) < 465)
        valid(k) = false;
    end
end

P = pts(valid, :);
rad_j1 = hypot(P(:,1) - C(1,1), P(:,2) - C(1,2));
forward_reach = -min(P(:,1)) - 294.0; % 超出前轮外缘 (-294 mm) 距离
side_reach = max(abs(P(:,2))) - 260.0; % 超出车身侧轮外缘 (260 mm) 距离

stats = struct( ...
    'valid_samples', size(P,1), ...
    'z_min_mm', min(P(:,3)), ...
    'z_max_mm', max(P(:,3)), ...
    'max_radial_from_J1_mm', max(rad_j1), ...
    'forward_beyond_front_tire_mm', forward_reach, ...
    'lateral_beyond_side_tire_mm', side_reach, ...
    'upper_arm_mm', norm(C(3,[1,3]) - C(2,[1,3])), ...
    'forearm_mm', norm(C(5,[1,3]) - C(3,[1,3])), ...
    'wrist_to_grip_mm', norm(p_grip0 - C(5,:)) ...
);
disp(stats);

% 绘制侧视 X-Z 与俯视 X-Y 可达工作空间截面图
f = figure('Visible','off','Color','w','Position',[80,80,1100,480]);
tiledlayout(f,1,2,'TileSpacing','compact','Padding','compact');

ax1 = nexttile; hold(ax1,'on'); box(ax1,'on');
idx_side = abs(P(:,2)) < 120;
scatter(ax1, -P(idx_side,1), P(idx_side,3), 4, P(idx_side,3), 'filled', 'MarkerFaceAlpha', 0.35);
xlabel(ax1, '车头前向坐标 -X / mm'); ylabel(ax1, '离地高度 Z / mm');
title(ax1, '工业六轴机械臂对称面 (|Y|<120 mm) 可达空间包络');
grid(ax1,'on');

ax2 = nexttile; hold(ax2,'on'); box(ax2,'on');
idx_mid = P(:,3) > 450 & P(:,3) < 950;
scatter(ax2, -P(idx_mid,1), P(idx_mid,2), 4, P(idx_mid,3), 'filled', 'MarkerFaceAlpha', 0.35);
xlabel(ax2, '车头前向坐标 -X / mm'); ylabel(ax2, '车体横向坐标 Y / mm');
title(ax2, '主结果层高度带 (Z=450~950 mm) 水平作业扇面');
axis(ax2,'equal'); grid(ax2,'on');

exportgraphics(f, fullfile(output_dir, 'matlab_six_axis_workspace.png'), 'Resolution', 300);
close(f);
end

function R = axang_rot(u, theta)
c = cos(theta); s = sin(theta); k = 1 - c;
x = u(1); y = u(2); z = u(3);
R = [c+x*x*k,   x*y*k-z*s, x*z*k+y*s;
     y*x*k+z*s, c+y*y*k,   y*z*k-x*s;
     z*x*k-y*s, z*y*k+x*s, c+z*z*k];
end
