function sweep_platform_pitch()
% Same geometry, road and closure as v6_rough_ground_compare; vary only
% the empirical pitch coefficient. Outputs describe the articulated model.
out=fileparts(mfilename('fullpath'));
p=struct('radius',55,'track',488,'span',462,'zeroWheelZ',-95);
leftRoad=[680 175 45;1370 195 -33;2100 115 -52];
rightRoad=[780 190 34;1380 195 -24;2240 115 -52];
s=(0:5:2800).';
xx=-350:.5:3150;
u=linspace(-p.radius,p.radius,221).';
arc=sqrt(max(0,p.radius^2-u.^2));
eL=griddedInterpolant(xx,max(road(xx+u,leftRoad)+arc,[],1),'linear','none');
eR=griddedInterpolant(xx,max(road(xx+u,rightRoad)+arc,[],1),'linear','none');
C=cad_geometry(p);
flatQ=side_solution(C,0,0,eL,[0;0],p);
gains=[.72,.76,.80,.84,.88,.92,.96,1];
columns={'gain','station_mm','reference_heave_mm','pitch_deg','roll_deg','max_gap_mm'};
output=zeros(numel(s)*numel(gains),numel(columns));
for j=1:numel(gains)
    qL=flatQ; qR=flatQ;
    for k=1:numel(s)
        X=s(k);
        dh=.5*(eL(X+p.span/2)+eR(X+p.span/2)-eL(X-p.span/2)-eR(X-p.span/2));
        th=gains(j)*atan2(dh,p.span);
        [qL,hL,gL]=side_solution(C,X,th,eL,qL,p);
        [qR,hR,gR]=side_solution(C,X,th,eR,qR,p);
        output((j-1)*numel(s)+k,:)=[gains(j),X,(hL+hR)/2,rad2deg(th),atan2d(hL-hR,p.track),max([gL;gR])];
    end
end
writetable(array2table(output,'VariableNames',columns),fullfile(out,'own_gain_station_trace.csv'));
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

function d=required_height(C,q,th,X,e)
xy=wheel_geometry(C,q,th);
d=e(X+xy(:,1))-xy(:,2);
end
