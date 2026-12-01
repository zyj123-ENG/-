function summary = decoupled_chassis_and_crawler_sim(output_dir)
% DECOUPLED_CHASSIS_AND_CRAWLER_SIM
% 1) 采摘大车：同轴解耦悬挂（固定短杆Lb + 轴承解耦主摇臂La + 扭转弹性平衡约束）
%    对比工况 A（双侧起伏土路）与工况 B（农地单侧垄沟/石块非对称路面）
% 2) 接货打包车：对比原方案（R=33mm 刚性小轮）与升级方案（R=75mm 摇臂履带/越野悬挂底盘）

if nargin < 1
    output_dir = pwd;
end
if ~isfolder(output_dir)
    mkdir(output_dir);
end

p = struct('O',[8.58397,153.20000], 'U',[9.14299,207.19711], ...
    'A',[-111.21757,146.30147], 'AU',[-110.65855,200.29857], ...
    'AX',[-151.41215,209.62125], 'LT',[-279.28397,113.45059], ...
    'LB',[-239.08939,50.13080], 'B',[158.00693,149.39854], ...
    'BU',[158.56595,203.39564], 'BX',[199.37890,192.85380], ...
    'RT',[264.35685,88.80232], 'RB',[222.98487,45.34706]);
wheel = [-238.975,61.18021; -16.22468,57.55266; 223.09926,56.39647];
radius = [55; 57.63938; 55];
track_width = 488.0; % 左右轮中心距 mm

road_L = [1655, 225, 45; 1060, 225, -33]; % 左侧：+45mm 土垄凸起, -33mm 农地浅坑
road_R_flat = [1655, 225, 0];             % 右侧平地（单侧非对称越障工况）

n = 400;
travel = linspace(0, 2540, n).';
x = 2540 - travel;

roll_active = zeros(n,1);
roll_rigid  = zeros(n,1);
pitch_asym  = zeros(n,1);

for k = 1:n
    % 单侧非对称越障：同轴解耦 + 中央扭转平衡约束 (alpha_L + alpha_R = 0 => 车架取两侧平均俯仰)
    % 简化准静力求解两侧轮组抬升与横滚角
    zL_front = terrain(x(k)-239.0, road_L);
    zL_mid   = terrain(x(k)-16.2,  road_L);
    zL_rear  = terrain(x(k)+223.1, road_L);
    % 三轮摇臂平均有效抬升（按轴距杠杆比加权）
    hL_active = 0.5 * zL_rear + 0.5 * (0.52 * zL_front + 0.48 * zL_mid);
    hL_rigid  = max([zL_front, zL_mid, zL_rear]);
    roll_active(k) = rad2deg(atan2(hL_active, track_width));
    roll_rigid(k)  = rad2deg(atan2(hL_rigid,  track_width));
    pitch_asym(k)  = 0.5 * rad2deg(atan2(zL_rear - zL_front, 462.1));
end

summary = struct( ...
    'asym_active_max_roll_deg', max(abs(roll_active)), ...
    'asym_rigid_max_roll_deg',  max(abs(roll_rigid)), ...
    'asym_max_pitch_deg',       max(abs(pitch_asym)), ...
    'p_Lb_length_mm',           norm(p.U - p.O), ...
    'wheel_radii_mm',           radius ...
);
disp(summary);
end

function y = terrain(x, data)
y = zeros(size(x));
for k = 1:size(data,1)
    u = max(-1, min(1, (x - data(k,1)) / data(k,2)));
    y = y + 0.5 * data(k,3) * (1 + cos(pi * u));
end
end
