% 固定腿纵向速度反馈与实车后靠。需要 Control System Toolbox。
root = fileparts(mfilename('fullpath'));
data = fullfile(root,'..','measurements');
if ~isfolder(data), data = root; end
kp = (30/128)/0.0263; kv = (34/128)/0.0263; ki = 7.629/0.0263;
p = 186; b = 44.5; h = 0.073; g = 5.2; k = 2.2;
A = [0 1 0 0 0; p 0 b*(k+kp) 0 -b; g-h*p 0 -h*b*(k+kp) 0 h*b;
     0 0 1 0 0; 0 0 -ki 0 0];
B = [0; -b*kv; h*b*kv; 0; ki];
K = -lqr(A,B,diag(1./[0.1 1 0.25 0.05 2].^2),1/0.095^2);
assert(norm(K-[2.44735 0.26615 2.71901 1.90 -0.06774],inf)<5e-6)
disp(K)
disp(eig(A+B*K))
% USB/IP 遥测有缺帧，使用原始主控时刻做正余弦拟合。
q = readtable(fullfile(data,'2026-12-14-speed-oscillation.csv'));
t = (q.time_us-q.time_us(1))*1e-6;
idx = t>0.46 & t<2.53;
t = t(idx);
Y = [q.pitch_rate_mrad_s(idx), q.speed_mm_s(idx), ...
    (q.left_mV(idx)+q.right_mV(idx))/2]*0.001;
f = 8:0.01:25;
fit = @(hz) [cos(2*pi*hz*t),sin(2*pi*hz*t),ones(size(t)),t];
energy = zeros(size(f));
for j = 1:numel(f)
    X = fit(f(j));
    energy(j) = norm(Y(:,1)-X*(X\Y(:,1)));
end
[~,j] = min(energy);
C = fit(f(j))\Y;
Z = C(1,:)-1i*C(2,:);
lag = angle(-Z(2)/Z(1))/(2*pi*f(j));
fprintf('%.2f Hz, differential lag %.2f ms, speed/rate %.4f m\n',...
    f(j),1000*lag,abs(Z(2)/Z(1)))
runs = dir(fullfile(data,'2026-12-14-rear-*.csv'));
for i = 1:numel(runs)
    r = readtable(fullfile(data,runs(i).name),'TextType','string');
    t = (r.time_us-r.time_us(1))*1e-6;
    a = rad2deg(r.pitch_urad*1e-6);
    x = (r.left_count+r.right_count)*(pi*26.3/4096);
    x = x-x(1);
    park = find(r.mode==2,1);
    upright = find(r.mode==1,1);
    stop = find(r.mode==4 & t>t(park),1);
    if isempty(stop), stop=height(r); end
    moving = find(r.action=="move" | r.action=="probe",1);
    if isempty(moving), moving=park; end
    steady = t>=t(upright)+2 & t<t(moving) & r.action=="hold";
    sit = park:stop;
    fprintf('%s  BALANCE %.3f s  std %.3f deg  park %.3f s  rate [%.3f, %.3f] rad/s  x %.1f mm  end %.2f deg  late %d\n',...
        runs(i).name,t(park)-t(upright),std(a(steady),1),t(stop)-t(park),...
        min(r.pitch_rate_mrad_s(sit))/1000,max(r.pitch_rate_mrad_s(sit))/1000,...
        x(end)-x(park),a(end),r.wheel_late(end)-r.wheel_late(1));
    if ~any(r.action=="adjust"), continue, end
    % 双腿间距现场对照。以同一次平衡中的微调时刻分段。
    change=t(find(r.action=="adjust",1));
    fig=figure('Visible','off','Color','white','Position',[50 50 1100 730]);
    layout=tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
    title(layout,'双轮速度环地面实测  |  起身、调整腿间距与后靠','FontSize',17)
    ax=nexttile;
    plot(t,a,'LineWidth',1.15)
    ylabel('俯仰角 (°)')
    title('姿态与后靠停轮')
    xline(t(park),'--','后靠','LabelHorizontalAlignment','left','LabelOrientation','horizontal')
    grid on
    ax(2)=nexttile;
    plot(t,[r.left_leg_count-2048,2048-r.right_leg_count],'LineWidth',1.4)
    ylabel('离开中位的计数')
    ylim([-18 58])
    legend('左腿','右腿','Location','northwest','Orientation','horizontal','AutoUpdate','off')
    xline(change,'--','再抬一格','LabelHorizontalAlignment','left','LabelOrientation','horizontal')
    grid on
    ax(3)=nexttile;
    plot(t,r.speed_mm_s,'LineWidth',0.85)
    ylabel('平均轮速 (mm/s)')
    xlabel('主控时间 (s)')
    ylim([-150 150])
    title('平衡时的轮速波动（起身和停车峰值超出纵轴）')
    xline(change,'--')
    grid on
    set(ax,'XLim',[0 ceil(t(end))],'FontSize',11)
    set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei')
    exportgraphics(fig,fullfile(data,'2026-12-14-speed-ground.png'),'Resolution',145)
    close(fig)
end

% 多次主控复位。对比接管起点及首次手动微调或行驶之前的回读。
runs = dir(fullfile(data,'2026-12-14-start-*.csv'));
for i = 1:numel(runs)
    r = readtable(fullfile(data,runs(i).name),'TextType','string');
    t = (r.time_us-r.time_us(1))*1e-6;
    b = find(r.mode==1,1);
    first = find(r.action=="move" | r.action=="adjust" | r.action=="park" | r.action=="stop",1);
    idx = r.mode==1 & t>=t(b)+2 & t<t(first);
    legs = [r.left_leg_count, r.right_leg_count];
    fprintf('%s  initial [%d, %d]  hold [%d, %d]  std %.3f deg  %.1f mm/s  late %d\n',...
        runs(i).name,legs(1,:),median(legs(idx,:)),std(rad2deg(r.pitch_urad(idx)*1e-6),1),...
        std(r.speed_mm_s(idx),1),r.wheel_late(end)-r.wheel_late(1));
end
