function format_report_charts(csv_file, out_dir)
% Replot the verified trace at the 140 mm insertion width of Figures 8 and 9.
t = readtable(csv_file);
assert(height(t) == 509);
[gap, at] = max(t.locked_max_gap_mm);
assert(abs(gap - 45) < .01 && t.travel_mm(at) == 870);
assert(max(abs(t.active_max_gap_mm)) < .0001);

[f, ax1, ax2] = open_chart(333);
plot(ax1,t.travel_mm,t.road_mm,'k-','LineWidth',1.05);
standard_axes(ax1,[-49 54],[-40,-20,0,20,40]);
axis_label(ax1,'路面高程','\itz_{\rm g}\rm','mm');

p = plot(ax2,t.travel_mm,t.locked_max_gap_mm,'k-','LineWidth',1.05);
q = plot(ax2,t.travel_mm,t.active_max_gap_mm,'k--','LineWidth',1.05);
standard_axes(ax2,[-5 53],[0,10,20,30,40,50]);
plot(ax2,t.travel_mm(at),gap,'ko','MarkerFaceColor','white','MarkerSize',4,'LineWidth',.8);
text(ax2,t.travel_mm(at)+55,gap,sprintf('%.1f mm',gap),'FontName','Times New Roman', ...
    'FontSize',9,'VerticalAlignment','middle');
axis_label(ax2,'最大轮地间隙','\itc_{\rm max}\rm','mm');
legend(ax2,[p q],{'悬架锁定','悬架活动'},'Location','northeast', ...
    'Box','off','FontName','SimSun','FontSize',9);
save_chart(f,fullfile(out_dir,'chassis_gap.png'));

[f, ax1, ax2] = open_chart(242);
p = plot(ax1,t.travel_mm,t.La_deg,'k-','LineWidth',1.05);
q = plot(ax1,t.travel_mm,t.Lh_relative_deg,'k--','LineWidth',1.05);
r = plot(ax1,t.travel_mm,t.body_pitch_deg,'k-.','LineWidth',1.05);
standard_axes(ax1,[-13 21],[-10,0,10,20]);
axis_label(ax1,'姿态角','\it\alpha\rm, \it\beta\rm, \it\phi\rm','°');
right_legend(ax1,[p q r],{'{\fontname{SimSun}主摇臂} {\fontname{Times New Roman}\it\alpha}', ...
    '{\fontname{SimSun}摆臂} {\fontname{Times New Roman}\it\beta}', ...
    '{\fontname{SimSun}车架俯仰} {\fontname{Times New Roman}\it\phi}'},183);

p = plot(ax2,t.travel_mm,1e6*t.front_carrier_deg,'k-','LineWidth',1.05);
q = plot(ax2,t.travel_mm,1e6*t.rear_carrier_deg,'k--','LineWidth',1.05);
standard_axes(ax2,[-2.5 2.5],-2:2);
axis_label(ax2,'承载板偏转角','\it\delta\rm','(10^{-6} °)');
right_legend(ax2,[p q],{'车头承载板','果箱端承载板'},74);
save_chart(f,fullfile(out_dir,'chassis_angles.png'));
end

function [f,a,b] = open_chart(plot_width)
f = figure('Visible','off','Color','w','InvertHardcopy','off', ...
    'Units','points','Position',[90,90,14/2.54*72,8.46/2.54*72]);
set(f,'PaperUnits','centimeters','PaperSize',[14,8.46], ...
    'PaperPosition',[0 0 14 8.46],'PaperPositionMode','manual');
a = axes(f,'Units','points','Position',[51,151,plot_width,76]);
b = axes(f,'Units','points','Position',[51,33,plot_width,77]);
hold(a,'on'); hold(b,'on');
end

function standard_axes(ax, range, ticks)
set(ax,'FontName','Times New Roman','FontSize',9,'TickDir','out','Box','on', ...
    'Color','w','XColor','k','YColor','k','LineWidth',.6,'TickLength',[.013,.013], ...
    'XLim',[0,2540],'XTick',0:500:2500,'YLim',range,'YTick',ticks);
ax.XAxis.Exponent = 0;
ax.YAxis.Exponent = 0;
xlabel(ax,'{\fontname{SimSun}车架行程} {\fontname{Times New Roman}\its\rm / mm}', ...
    'Interpreter','tex','FontSize',9,'Color','k');
end

function axis_label(ax, chinese, name, units)
s = ['{\fontname{SimSun}',chinese,'} {\fontname{Times New Roman}',name,' / ',units,'}'];
ylabel(ax,s,'Interpreter','tex','FontSize',9,'Color','k');
end

function right_legend(ax, lines, labels, y)
l = legend(ax,lines,labels,'FontName','SimSun','FontSize',9,'Box','off', ...
    'Interpreter','tex','Units','points');
l.Position(1:2) = [305,y];
end

function save_chart(f, filename)
print(f,filename,'-dpng','-r600');
close(f);
end
