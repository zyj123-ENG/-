function summary = v6_rough_ground_compare(out, options)
% Geometry-first, two fixed-track, quasi-static comparison. Units mm/N.
% Run: matlab -batch "addpath('.../matlab');v6_rough_ground_compare"
% Run sensitivity: v6_rough_ground_compare(out,'sensitivity')
% Commercial/NASA names identify reference archetypes, never model specifications.
% Wheel width, lateral/camber contact, soil, control, friction and dynamics excluded.
if nargin < 1
    out = fileparts(mfilename('fullpath'));
end
if nargin<2, options=struct(); end
if (ischar(options) || isstring(options)) && strcmpi(options,'sensitivity')
    summary=ditch_sensitivity(out);
    return
end
if ~isfield(options,'ditchDepth'), options.ditchDepth=52; end
if ~isfield(options,'writeOutputs'), options.writeOutputs=true; end
validateattributes(options.ditchDepth,{'numeric'},{'scalar','real','finite','positive'});
if options.writeOutputs && ~isfolder(out), mkdir(out); end

p = struct('radius',55, 'track',488, 'span',462, 'mass',40, ...
    'zeroWheelZ',-95, 'travel',2800, 'ds',5, 'contactTol',.5, ...
    'stroke',35, 'preload',25);
p.leftRoad = [680 175 45; 1370 195 -33; 2100 115 -options.ditchDepth];
p.rightRoad = [780 190 34; 1380 195 -24; 2240 115 -options.ditchDepth];
s = (0:p.ds:p.travel).';
n = numel(s);
trackX = -350:.5:(p.travel+350);
hL = road(trackX,p.leftRoad);
hR = road(trackX,p.rightRoad);
u = linspace(-p.radius,p.radius,221).';
arc = sqrt(max(0,p.radius^2-u.^2));
% Tabulate the exact rolling-centre upper envelope to the offset/grid resolution.
ground = @(X,side) interp1(trackX,side,X,'linear',NaN);
eL = griddedInterpolant(trackX, max(road(trackX+u,p.leftRoad)+arc,[],1),'linear','none');
eR = griddedInterpolant(trackX, max(road(trackX+u,p.rightRoad)+arc,[],1),'linear','none');
ids = ["v6_cad_articulated","v6_locked","jackal_rigid_proxy", ...
       "scout_independent_proxy","nasa_differential_proxy"];
labels = ["V6 联动六轮","V6 平地姿态锁定","Jackal 式四轮刚性", ...
          "Scout 式四轮独悬","NASA 式六轮差动"];
counts = [6 6 4 4 6];
gaps = zeros(n,6,5);
heave = zeros(n,5);
pitch = heave; roll = heave; compression = heave;
loadBalance = nan(n,5);
utilization = nan(n,5);
v6Joint = [0;0]; nasaJoint = v6Joint;
C = cad_geometry(p);
N = nasa_geometry(p);
flatQ = side_solution(C,0,0,eL,v6Joint,p);
flatX = wheel_geometry(C,flatQ,0);
x6 = flatX(:,1);
x4 = [p.span/2;-p.span/2];
projR = [0;0;0];
proj4 = projR; projI = projR;
paL = flatQ; paR = flatQ;
naL = nasaJoint; naR = nasaJoint;

for i=1:n
    X = s(i);
    % V6 has no assumed transverse differential. Assign the measured project's
    % prior 0.72 end-chord pitch convention as one explicit pose policy.
    th = .72*atan2(.5*(eL(X+p.span/2)+eR(X+p.span/2)-eL(X-p.span/2)-eR(X-p.span/2)),p.span);
    [paL,aL,gl] = side_solution(C,X,th,eL,paL,p);
    [paR,aR,gr] = side_solution(C,X,th,eR,paR,p);
    gaps(i,:,1) = [gl;gr].';
    heave(i,1)=(aL+aR)/2;
    pitch(i,1)=rad2deg(th);
    roll(i,1)=atan2d(aL-aR,p.track);
    utilization(i,1)=max(abs(rad2deg([paL,paR]))./[23;30],[],'all');

    [v,g,~,~,projR] = frame4or6(x6,X,eL,eR,p,projR,false);
    gaps(i,:,2)=g.';
    [heave(i,2),pitch(i,2),roll(i,2)] = attitude(v,p);

    [v,g,~,~,proj4] = frame4or6(x4,X,eL,eR,p,proj4,false);
    gaps(i,:,3)=[g(1);NaN;g(2);g(3);NaN;g(4)].';
    [heave(i,3),pitch(i,3),roll(i,3)] = attitude(v,p);

    [v,g,cp,err,projI] = frame4or6(x4,X,eL,eR,p,projI,true);
    gaps(i,:,4)=[g(1);NaN;g(2);g(3);NaN;g(4)].';
    [heave(i,4),pitch(i,4),roll(i,4)] = attitude(v,p);
    compression(i,4)=cp;
    loadBalance(i,4)=err;

    % Independent absolute rocker solves plus alpha_L + alpha_R = 2*pitch.
    % Thus the relative rocker angles about the frame are equal and opposite.
    [naL,bL,gnL] = side_solution(N,X,0,eL,naL,p);
    [naR,bR,gnR] = side_solution(N,X,0,eR,naR,p);
    if abs(naL(1)-naR(1))/2 > deg2rad(23)
        [naL,naR,bL,bR,gnL,gnR]=nasa_at_limit(N,X,eL,eR,naL,naR);
    end
    utilization(i,5)=max(abs(rad2deg([(naL(1)-naR(1))/2;naL(2);naR(2)]))./[23;30;30]);
    gaps(i,:,5)=[gnL;gnR].';
    heave(i,5)=(bL+bR)/2;
    pitch(i,5)=rad2deg((naL(1)+naR(1))/2);
    roll(i,5)=atan2d(bL-bR,p.track);
end

gmax = squeeze(max(gaps,[],2,'omitnan'));
allContact = gmax<=p.contactTol;
assert(all(isfinite([gmax,heave,pitch,roll]),'all'), 'Non-finite simulation result.');
assert(all(gaps(isfinite(gaps)) >= -1e-9), 'Negative wheel clearance.');
assert(max(loadBalance,[],'all','omitnan') < .15,'Spring model equilibrium residual too high.');
assert(max(compression,[],'all')<.5,'Suspension stop regularization exceeded 0.5 mm.');

summary = table(ids.',labels.',counts.',n*ones(5,1), repmat(p.mass,5,1), ...
    repmat(p.radius,5,1), repmat(p.track,5,1), repmat(p.span,5,1), ...
    repmat(p.contactTol,5,1),max(gmax,[],1).',sum(allContact,1).',100*mean(allContact,1).', ...
    min(pitch,[],1).',max(pitch,[],1).',max(abs(pitch),[],1).', ...
    min(roll,[],1).',max(roll,[],1).',max(abs(roll),[],1).', ...
    max(compression,[],1).',max(loadBalance,[],1,'omitnan').', ...
    'VariableNames', {'model','archetype','wheel_count','sample_count','nominal_mass_kg', ...
    'wheel_radius_mm','track_width_mm','axle_span_mm','contact_tol_mm','peak_gap_mm', ...
    'all_contact_samples','all_contact_pct','pitch_min_deg','pitch_max_deg','pitch_abs_peak_deg', ...
    'roll_min_deg','roll_max_deg','roll_abs_peak_deg','max_stop_overtravel_mm','load_residual_equiv_N'});
summary.ditch_depth_mm=repmat(options.ditchDepth,height(summary),1);
summary.peak_articulation_fraction=max(utilization,[],1,'omitnan').';
summary.articulation_limit_samples=sum(utilization>=1-1e-7,1).';
if ~options.writeOutputs, return, end
writetable(summary,fullfile(out,'rough_ground_summary.csv'),'Encoding','UTF-8');
trace = table(repelem(ids.',n),repmat(s,5,1),repmat(ground(s,hL),5,1), ...
    repmat(ground(s,hR),5,1),heave(:),pitch(:),roll(:),gmax(:),allContact(:), ...
    reshape(gaps(:,1,:),[],1),reshape(gaps(:,2,:),[],1),reshape(gaps(:,3,:),[],1), ...
    reshape(gaps(:,4,:),[],1),reshape(gaps(:,5,:),[],1),reshape(gaps(:,6,:),[],1), ...
    compression(:),loadBalance(:),utilization(:), ...
    'VariableNames',{'model','station_mm','terrain_L_ref_mm','terrain_R_ref_mm', ...
    'reference_heave_mm','pitch_deg','roll_deg','max_gap_mm','all_contact', ...
    'LF_gap_mm','LM_gap_mm','LR_gap_mm','RF_gap_mm','RM_gap_mm','RR_gap_mm', ...
    'stop_overtravel_mm','load_residual_equiv_N','articulation_fraction'});
writetable(trace,fullfile(out,'rough_ground_trace.csv'),'Encoding','UTF-8');
draw_results(out,s,[ground(s,hL),ground(s,hR)],gmax,pitch,roll,labels,p);
disp(summary);
end

function result = ditch_sensitivity(out)
% Vary only the common ditch depth. Reference route, shoulder width,
% 140-mm lane phase shift, pose policy and suspension assumptions stay fixed.
depths=[35,52,70];
for k=1:numel(depths)
    rows=v6_rough_ground_compare(out,struct('ditchDepth',depths(k),'writeOutputs',false));
    if k==1, result=rows; else, result=[result; rows]; end %#ok<AGROW>
end
if ~isfolder(out), mkdir(out); end
writetable(result,fullfile(out,'rough_ground_sensitivity.csv'),'Encoding','UTF-8');
draw_sensitivity(out,result,depths);
disp(result(:,{'model','ditch_depth_mm','peak_gap_mm','all_contact_pct', ...
    'pitch_abs_peak_deg','roll_abs_peak_deg','peak_articulation_fraction','articulation_limit_samples'}));
end

function y = road(x, features)
y = zeros(size(x));
for j=1:size(features,1)
    xi=max(-1,min(1,(x-features(j,1))/features(j,2)));
    y = y + .5*features(j,3)*(1+cos(pi*xi));
end
end

function C = cad_geometry(p)
% Original CAD side points from chassis_kinematics.m; normalize station span,
% sign (+X forward), radius and nominal tread height to compare architectures.
raw = [-238.975,61.18021; -16.22468,57.55266; 223.09926,56.39647];
mid = mean(raw([1 3],1));
factor = p.span/(raw(3,1)-raw(1,1));
T = @(v) [(mid-v(:,1))*factor,v(:,2)-153.2];
C = struct('cad',true, 'O',T([8.58397,153.2]),'A',T([-111.21757,146.30147]), ...
    'LB',T([-239.08939,50.13080]),'RB',T([222.98487,45.34706]), ...
    'W',T(raw));
C.W(:,2)=p.zeroWheelZ;
end

function C = nasa_geometry(p)
% Front wheel is on the rocker and middle/rear wheels on the bogie.
% Axle positions and pivots are normalized illustration assumptions.
C = struct('cad',false,'O',[0 0],'A',[-110 -20], ...
    'W',[p.span/2 p.zeroWheelZ; 0 p.zeroWheelZ; -p.span/2 p.zeroWheelZ]);
end

function xy=wheel_geometry(C,q,th)
a=q(1); b=q(2);
aNext=C.O+turn(C.A-C.O,a);
if C.cad
    % Ideal parallelogram carrier orientation constant relative to frame.
    front = aNext+turn(C.LB-C.A,a+b)+(C.W(1,:)-C.LB);
    middle = aNext+turn(C.W(2,:)-C.A,a+b);
    rear = C.O+turn(C.RB-C.O,a)+(C.W(3,:)-C.RB);
else
    front=C.O+turn(C.W(1,:)-C.O,a);
    middle=aNext+turn(C.W(2,:)-C.A,a+b);
    rear=aNext+turn(C.W(3,:)-C.A,a+b);
end
xy=turn([front;middle;rear],th);
end

function y = turn(x,a)
y=x*[cos(a) sin(a);-sin(a) cos(a)];
end

function [q,h,g] = side_solution(C,X,th,e,q,p)
% Equalizing required pivot heights is the zero-penetration all-contact closure.
% At bounds, minimize height spread locally and expose the residual as gap.
if C.cad
    limits=deg2rad([23;30]);
else
    limits=deg2rad([35;30]); % Absolute rocker. Relative rocker is checked separately.
end
height = @(z) required_height(C,z,th,X,e);
res = @(z) diff(height(z));
for j=1:20
    r=res(q);
    if norm(r,inf) < 1e-5, break, end
    E=1e-5*eye(2);
    J=[res(q+E(:,1))-res(q-E(:,1)),res(q+E(:,2))-res(q-E(:,2))]/(2e-5);
    dq=(J.'*J+1e-8*eye(2))\(J.'*r);
    improved=false;
    for k=0:13
        qt=min(limits,max(-limits,q-dq/2^k));
        if norm(res(qt)) < norm(r)-1e-11
            q=qt; improved=true; break
        end
    end
    if ~improved, break, end
end
d=height(q); h=max(d); g=h-d;
assert(all(g>=-1e-10) && max(g)<p.span);
end

function [ql,qr,hl,hr,gl,gr] = nasa_at_limit(C,X,eL,eR,ql,qr)
% If equalizer travel saturates, solve both tracks with fixed maximal relative
% angle and preserve the remaining contact mismatch as gap on each side.
halfDifference=sign(ql(1)-qr(1))*deg2rad(23);
meanBound=deg2rad(35)-abs(halfDifference);
limits=[meanBound;deg2rad(30);deg2rad(30)];
x=max(-limits,min(limits,[(ql(1)+qr(1))/2;ql(2);qr(2)]));
fn=@(z)[diff(required_height(C,[z(1)+halfDifference;z(2)],0,X,eL)); ...
        diff(required_height(C,[z(1)-halfDifference;z(3)],0,X,eR))];
for it=1:26
    a=fn(x);
    if norm(a,inf)<1e-5, break, end
    J=zeros(4,3); d=1e-5*eye(3);
    for j=1:3
        J(:,j)=(fn(x+d(:,j))-fn(x-d(:,j)))/(2e-5);
    end
    step=(J.'*J+1e-8*eye(3))\(J.'*a);
    improved=false;
    for k=0:13
        t=max(-limits,min(limits,x-step/2^k));
        if norm(fn(t))<norm(a)-1e-11
            x=t; improved=true; break
        end
    end
    if ~improved, break, end
end
ql=[x(1)+halfDifference;x(2)];
qr=[x(1)-halfDifference;x(3)];
dl=required_height(C,ql,0,X,eL);
dr=required_height(C,qr,0,X,eR);
hl=max(dl); hr=max(dr); gl=hl-dl; gr=hr-dr;
end

function d=required_height(C,q,th,X,e)
xy=wheel_geometry(C,q,th);
d=e(X+xy(:,1))-xy(:,2);
end

function [v,g,cp,err,next]=frame4or6(x,X,eL,eR,p,v,sprung)
if all(v==0), v(1)=p.radius-p.zeroWheelZ; end
m=numel(x);
y=p.track/2*[ones(m,1);-ones(m,1)];
A=[ones(2*m,1),[x;x]/(p.span/2),y/(p.track/2)];
cp=0; err=NaN;
for pass=1:12
    theta=atan2(v(2),p.span/2);
    projectedX=cos(theta)*x-sin(theta)*p.zeroWheelZ;
    req=[eL(X+projectedX);eR(X+projectedX)]-p.zeroWheelZ;
    if sprung
        nv=sprung_pose(A,req,p,v);
    else
        nv=rigid_pose(A,req,v);
    end
    if norm(nv-v,inf)<.0001, v=nv; break, end
    % Relax a possible support-triangle swap without masking residual.
    v=.68*nv+.32*v;
end
theta=atan2(v(2),p.span/2);
projectedX=cos(theta)*x-sin(theta)*p.zeroWheelZ;
req=[eL(X+projectedX);eR(X+projectedX)]-p.zeroWheelZ;
if sprung
    v=sprung_pose(A,req,p,v);
    c=req-A*v;
    g=max(0,-p.stroke-c);
    cp=max(0,max(c)-p.stroke);
    W=p.mass*9.81;
    k=W/(4*p.preload);
    F=k*max(0,c+p.preload)+100*k*max(0,c-p.stroke);
    err=norm(A.'*F-[W;0;0],inf);
else
    v=rigid_pose(A,req,v);
    g=max(0,A*v-req);
end
next=v;
end

function v=rigid_pose(A,h,prev)
% Inspect supporting triangles whose convex hull includes the plan centre.
% Pick equilibrium with minimum centre height, tie-breaking by previous tilt.
j=nchoosek(1:size(A,1),3);
best=[Inf Inf]; v=prev;
for k=1:size(j,1)
    U=A(j(k,:),:);
    if abs(det(U))<1e-8, continue, end
    V=U\h(j(k,:));
    if any(A*V<h-1e-7) || any((U.')\[1;0;0]<-1e-9), continue, end
    f=[V(1),norm(V(2:3)-prev(2:3))];
    if f(1)<best(1)-1e-7 || (abs(f(1)-best(1))<=1e-7 && f(2)<best(2))
        v=V; best=f;
    end
end
assert(isfinite(best(1)),'Rigid no-penetration equilibrium not found.');
end

function v=sprung_pose(A,req,p,v)
% Positive unilateral sprung load and a regularized compression stop.
% At rest k*preload = W/4; fit force/moment equilibrium with damped Newton.
W=p.mass*9.81; k=W/(4*p.preload); ks=100*k;
target=[W;0;0];
energy=@(x) W*x(1)+.5*k*sum(max(0,req-A*x+p.preload).^2) ...
    + .5*ks*sum(max(0,req-A*x-p.stroke).^2);
for iter=1:40
    c=req-A*v;
    force=k*max(0,c+p.preload)+ks*max(0,c-p.stroke);
    grad=target-A.'*force;
    if norm(grad,inf)<1e-6, return, end
    stiff=k*(c>-p.preload)+ks*(c>p.stroke);
    H=A.'*(stiff.*A);
    dq=(H+1e-5*eye(3))\grad;
    for j=0:30
        trial=v-dq/2^j;
        if energy(trial)<energy(v)
            v=trial;
            break
        end
    end
end
end

function [h,pitch,roll]=attitude(v,p)
h=v(1);
pitch=atan2d(v(2),p.span/2);
roll=atan2d(v(3),p.track/2);
end

function draw_results(out,s,road2,gap,pitch,roll,labels,p)
fig=figure('Visible','off','Color','white','Position',[60 60 1300 825]);
tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
ax=nexttile(tl);
plot(ax,s,road2(:,1),'k-','LineWidth',1.3); hold(ax,'on');
plot(ax,s,road2(:,2),'k--','LineWidth',1.2);
legend(ax,{'左轮迹','右轮迹'},'Location','northwest','Box','off','FontName','SimSun');
ylabel(ax,'路面高程 z / mm');
format_axis(ax,p);
styles={'-','--',':','-.','-'};
marks={'o','s','^','v','x'};
panels={gap,pitch,roll};
names={'最大轮地间隙 / mm','机架俯仰 / (°)','机架横滚 / (°)'};
for k=1:3
    ax=nexttile(tl); hold(ax,'on');
    for j=1:5
        plot(ax,s,panels{k}(:,j),'Color','k','LineStyle',styles{j}, ...
            'Marker',marks{j},'MarkerIndices',(9*j):74:numel(s), ...
            'MarkerSize',4.2,'MarkerFaceColor','white','LineWidth',1.12);
    end
    if k==1
        legendAxes=ax;
    end
    ylabel(ax,names{k});
    format_axis(ax,p);
end
lg=legend(legendAxes,cellstr(labels),'Orientation','horizontal','NumColumns',5, ...
    'Box','off','FontName','SimSun','FontSize',10);
lg.Layout.Tile='south';
title(tl,'同轮径和轴距的双轮迹地面几何对比','FontName','SimSun','FontSize',13);
exportgraphics(fig,fullfile(out,'fig_rough_ground_compare.png'),'Resolution',260);
exportgraphics(fig,fullfile(out,'fig_rough_ground_compare.pdf'),'ContentType','vector');
close(fig);
end

function format_axis(ax,p)
set(ax,'FontName','SimSun','FontSize',10.5,'TickDir','out','TickLabelInterpreter','none');
box(ax,'on'); xlim(ax,[0 p.travel]);
xlabel(ax,'行程 s / mm');
end

function draw_sensitivity(out,result,depths)
% All three points are solved with the same route and only ditch depth changed.
fig=figure('Visible','off','Color','white','Position',[60 60 1180 480]);
tl=tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
mine=result(result.model=="v6_cad_articulated",:);
u=100*mine.peak_articulation_fraction;
ax=nexttile(tl);
plot(ax,depths,u,'ko-','LineWidth',1.4,'MarkerFaceColor','white'); hold(ax,'on');
yline(ax,100,'k:','关节行程上限','FontName','SimSun','LabelHorizontalAlignment','left');
for k=1:numel(depths)
    text(ax,depths(k),u(k)+3,sprintf('%.1f%%',u(k)), ...
         'HorizontalAlignment','center','FontName','SimSun');
end
ylim(ax,[0 110]);
xlabel(ax,'错位沟深 h / mm');
ylabel(ax,'最大角行程利用率 / %');
title(ax,'V6 联动六轮');
set(ax,'FontName','SimSun','FontSize',11,'TickDir','out');
xlim(ax,[30 75]); xticks(ax,depths); box(ax,'on');

ax=nexttile(tl);
hold(ax,'on');
order=["v6_cad_articulated","scout_independent_proxy","nasa_differential_proxy"];
styles={'ko-','kv-.','kx--'};
for j=1:numel(order)
    local=result(result.model==order(j),:);
    plot(ax,depths,local.roll_abs_peak_deg,styles{j}, ...
         'LineWidth',1.4,'MarkerFaceColor','white');
end
title(ax,'三种悬架构型');
xlabel(ax,'错位沟深 h / mm');
ylabel(ax,'机架横滚绝对峰值 / (°)');
legend(ax,{'V6 联动六轮','Scout 式四轮独悬','NASA 式六轮差动'}, ...
    'Location','northwest','Box','off','FontName','SimSun','FontSize',9.5);
set(ax,'FontName','SimSun','FontSize',11,'TickDir','out');
xlim(ax,[30 75]); xticks(ax,depths); ylim(ax,[0 4.5]); box(ax,'on');
title(tl,'错位沟深单因素敏感性','FontName','SimSun','FontSize',13);
exportgraphics(fig,fullfile(out,'fig_rough_ground_sensitivity.png'),'Resolution',300);
close(fig);
end