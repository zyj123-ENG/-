function stats = chassis_kinematics(output_directory)
% 几何越障仿真。长度统一为 mm，内部角度为 rad，输出角度为 deg。
% 在 MATLAB 当前目录运行 chassis_kinematics，或传入输出目录。
if nargin < 1
    output_directory = pwd;
end
if ~isfolder(output_directory)
    mkdir(output_directory);
end

p = struct('O',[8.58397,153.20000], 'U',[9.14299,207.19711], ...
    'A',[-111.21757,146.30147], 'AU',[-110.65855,200.29857], ...
    'AX',[-151.41215,209.62125], 'LT',[-279.28397,113.45059], ...
    'LB',[-239.08939,50.13080], 'B',[158.00693,149.39854], ...
    'BU',[158.56595,203.39564], 'BX',[199.37890,192.85380], ...
    'RT',[264.35685,88.80232], 'RB',[222.98487,45.34706]);
wheel = [-238.975,61.18021; -16.22468,57.55266; 223.09926,56.39647];
radius = [55; 57.63938; 55];
road_input = [1655,225,45; 1060,225,-33];
n = 509;
x_start = 2540;
travel = linspace(0,x_start,n).';
x = x_start - travel;
theta = .72 * atan2(terrain(x+223.1,road_input)-terrain(x-239.0,road_input),462.1);

fixed_joints = find_pose(p,wheel,radius,[],x_start,0,[0;0]);
angles = zeros(n,2);
active_gap = zeros(n,3);
rigid_gap = zeros(n,3);
yaw_axis = zeros(n,2);
link_error = zeros(n,1);
pose = fixed_joints;
for k = 1:n
    pose = find_pose(p,wheel,radius,road_input,x(k),theta(k),pose);
    [d,c,q] = required_height(pose,p,wheel,radius,road_input,x(k),theta(k));
    d0 = required_height(fixed_joints,p,wheel,radius,road_input,x(k),theta(k));
    active_gap(k,:) = (max(d)-d).';
    rigid_gap(k,:) = (max(d0)-d0).';
    angles(k,:) = rad2deg(pose).';
    yaw_axis(k,:) = rad2deg(c);
    link_error(k) = closure_error(p,q);
end

[locked_peak, k_peak] = max(max(rigid_gap,[],2));
stats = struct('samples',n, 'travel_mm',x_start, 'radii_mm',radius, ...
    'locked_peak_mm',locked_peak, 'locked_peak_travel_mm',travel(k_peak), ...
    'active_peak_mm',max(active_gap,[],'all'), ...
    'closure_max_mm',max(link_error), ...
    'carrier_max_deg',max(abs(yaw_axis),[],'all'), ...
    'rocker_range_deg',[min(angles(:,1)),max(angles(:,1))], ...
    'bogie_range_deg',[min(angles(:,2)),max(angles(:,2))], ...
    'pitch_range_deg',[min(rad2deg(theta)),max(rad2deg(theta))], ...
    'locked_flat_pose_deg',rad2deg(fixed_joints), ...
    'short_links_mm',[norm(p.U-p.O),norm(p.AU-p.A),norm(p.BU-p.B)], ...
    'front_span_mm',norm(p.A-p.O), 'rear_span_mm',norm(p.B-p.O), ...
    'outer_front_mm',[norm(p.LB-p.A),norm(p.LT-p.LB)], ...
    'outer_rear_mm',[norm(p.RB-p.B),norm(p.RT-p.RB)]);
assert(stats.active_peak_mm < .0001, '轮地几何方程未收敛');
assert(stats.closure_max_mm < .0001, '连杆孔距校核失败');
assert(stats.carrier_max_deg < .001, '舵轮承载板方向校核失败');
assert(locked_peak > 1, '锁定条件下应出现轮地间隙');

json_file = fopen(fullfile(output_directory,'chassis_metrics.json'),'w','n','UTF-8');
fprintf(json_file,'%s\n',jsonencode(stats,PrettyPrint=true));
fclose(json_file);
csv = table(travel,x,terrain(x,road_input),rad2deg(theta),angles(:,1),angles(:,2), ...
    max(active_gap,[],2),max(rigid_gap,[],2),yaw_axis(:,1),yaw_axis(:,2), ...
    'VariableNames',{'travel_mm','reference_x_mm','road_mm','body_pitch_deg','La_deg', ...
    'Lh_relative_deg','active_max_gap_mm','locked_max_gap_mm','front_carrier_deg','rear_carrier_deg'});
writetable(csv,fullfile(output_directory,'chassis_trace.csv'));
draw_gap(output_directory,travel,terrain(x,road_input),active_gap,rigid_gap,k_peak);
draw_angles(output_directory,travel,angles,rad2deg(theta),yaw_axis);
disp(stats);
end

function pose = find_pose(p,wheel,radius,road,x,theta,pose)
limits = [.40; .53];
for k = 1:28
    e = support_difference(pose,p,wheel,radius,road,x,theta);
    if norm(e,inf) < 2e-7
        return
    end
    jac = zeros(2,2);
    dx = 1e-5;
    for j = 1:2
        delta = zeros(2,1);
        delta(j) = dx;
        jac(:,j) = (support_difference(pose+delta,p,wheel,radius,road,x,theta) - ...
            support_difference(pose-delta,p,wheel,radius,road,x,theta))/(2*dx);
    end
    step = jac\e;
    for backtrack = 0:15
        trial = max(-limits,min(limits,pose-step*2^(-backtrack)));
        e_new = support_difference(trial,p,wheel,radius,road,x,theta);
        if norm(e_new,2) < norm(e,2)
            pose = trial;
            break
        end
    end
end
assert(norm(support_difference(pose,p,wheel,radius,road,x,theta),inf)<.00005, ...
    '路面坐标 %.2f mm 的联动悬架运动学求解失败',x);
end

function e = support_difference(pose,p,wheel,radius,road,x,theta)
d = required_height(pose,p,wheel,radius,road,x,theta);
e = [d(1)-d(2); d(3)-d(2)];
end

function [d,steer_angle,q] = required_height(pose,p,wheel,radius,road,x,theta)
a = pose(1);
b = pose(2);
q.O = p.O;
q.U = p.U;
q.A = p.O + turn(p.A-p.O,a);
q.B = p.O + turn(p.B-p.O,a);
q.RB = p.O + turn(p.RB-p.O,a);
q.AU = intersection(q.U,q.A,p.U,p.A,p.AU);
q.BU = intersection(q.U,q.B,p.U,p.B,p.BU);
q.AX = q.A + turn(p.AX-p.A,heading(p.AU-p.A,q.AU-q.A));
q.BX = q.B + turn(p.BX-p.B,heading(p.BU-p.B,q.BU-q.B));
q.LB = q.A + turn(p.LB-p.A,a+b);
q.LT = intersection(q.AX,q.LB,p.AX,p.LB,p.LT);
q.RT = intersection(q.BX,q.RB,p.BX,p.RB,p.RT);
steer_angle = [heading(p.LT-p.LB,q.LT-q.LB),heading(p.RT-p.RB,q.RT-q.RB)];
centres = [q.LB+turn(wheel(1,:)-p.LB,steer_angle(1)); ...
    q.A+turn(wheel(2,:)-p.A,a+b); q.RB+turn(wheel(3,:)-p.RB,steer_angle(2))];
d = zeros(3,1);
for i = 1:3
    centre = turn(centres(i,:),theta) + [x,0];
    offset = linspace(-radius(i),radius(i),257);
    envelope = terrain(centre(1)+offset,road) + sqrt(max(0,radius(i)^2-offset.^2));
    d(i) = max(envelope)-centre(2);
end
end

function e = closure_error(p,q)
links = {'O','A'; 'O','B'; 'B','RB'; 'O','U'; 'U','AU'; 'U','BU'; ...
    'A','AU'; 'A','AX'; 'B','BU'; 'B','BX'; 'A','LB'; 'AX','LT'; 'BX','RT'; ...
    'RB','RT'; 'LB','LT'};
e = 0;
for i = 1:size(links,1)
    a = links{i,1}; b = links{i,2};
    e = max(e,abs(norm(p.(a)-p.(b))-norm(q.(a)-q.(b))));
end
end

function point = intersection(c1,c2,p1,p2,goal)
l1 = norm(goal-p1);
l2 = norm(goal-p2);
v = c2-c1;
d = norm(v);
along = (l1*l1-l2*l2+d*d)/(2*d);
height_sqr = l1*l1-along*along;
assert(height_sqr >= -1e-6, '四杆机构越过可装配域');
side = sign(cross2(p2-p1,goal-p1));
direction = v/d;
point = c1 + along*direction + side*sqrt(max(0,height_sqr))*[-direction(2),direction(1)];
end

function y = terrain(x,data)
y = zeros(size(x));
for k = 1:size(data,1)
    u = max(-1,min(1,(x-data(k,1))/data(k,2)));
    y = y + .5*data(k,3)*(1+cos(pi*u));
end
end

function r = turn(v,angle)
c = cos(angle); s = sin(angle);
r = [c*v(1)-s*v(2),s*v(1)+c*v(2)];
end

function a = heading(old,new)
a = atan2(cross2(old,new),dot(old,new));
end

function value = cross2(a,b)
value = a(1)*b(2)-a(2)*b(1);
end

function f = chart_window()
f = figure('Visible','off','Color','white','Units','pixels','Position',[100,100,860,515]);
tiledlayout(f,2,1,'TileSpacing','compact','Padding','compact');
end

function grid_style(ax)
ax.FontName = 'SimSun';
ax.FontSize = 10.5;
ax.Box = 'on';
ax.TickDir = 'out';
xlim(ax,[0,2540]);
grid(ax,'off');
end

function draw_gap(out,s,road,active,locked,k_peak)
f = chart_window();
ax = nexttile;
plot(ax,s,road,'k-','LineWidth',1.55);
grid_style(ax);
ylabel(ax,'路面高程 z_g / mm','FontName','SimSun');
ax.XTickLabel = [];
ylim(ax,[-42,55]);
ax = nexttile;
hold(ax,'on');
mov = max(active,[],2);
still = max(locked,[],2);
plot(ax,s,still,'k-','LineWidth',1.70);
plot(ax,s,mov,'k--','LineWidth',1.40);
plot(ax,s(k_peak),still(k_peak),'ko','MarkerFaceColor','white');
text(ax,s(k_peak)+65,still(k_peak),sprintf('%.1f mm',still(k_peak)), ...
    'FontName','Times New Roman','VerticalAlignment','middle','FontSize',11);
grid_style(ax);
legend(ax,{'悬架锁定','悬架活动'},'FontName','SimSun','Location','northeast','Box','off');
xlabel(ax,'车架参考点前进行程 s / mm','FontName','SimSun');
ylabel(ax,'最大轮地间隙 c_{max} / mm','FontName','SimSun');
ylim(ax,[-3,max(still)+10]);
exportgraphics(f,fullfile(out,'chassis_gap.png'),'Resolution',300);
close(f);
end

function draw_angles(out,s,angles,theta,steer)
f = chart_window();
ax = nexttile;
hold(ax,'on');
plot(ax,s,angles(:,1),'k-','LineWidth',1.40);
plot(ax,s,angles(:,2),'k--','LineWidth',1.45);
plot(ax,s,theta,'k-.','LineWidth',1.20);
grid_style(ax);
legend(ax,{'主摇臂 \alpha','双轮摆臂 \beta','给定车架俯仰 \phi'}, ...
    'Location','eastoutside','Box','off','FontName','SimSun');
ylabel(ax,'姿态角 / (°)','FontName','SimSun');
ax.XTickLabel = [];
ax = nexttile;
hold(ax,'on');
plot(ax,s,steer(:,1)*1e6,'k-','LineWidth',1.50);
plot(ax,s,steer(:,2)*1e6,'k--','LineWidth',1.35);
grid_style(ax);
legend(ax,{'车头承载板','果箱端承载板'},'Location','eastoutside','Box','off','FontName','SimSun');
xlabel(ax,'车架参考点前进行程 s / mm','FontName','SimSun');
ylabel(ax,'承载板相对机架偏转 / (10^{-6} °)','FontName','SimSun');
exportgraphics(f,fullfile(out,'chassis_angles.png'),'Resolution',300);
close(f);
end
