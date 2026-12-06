function plot_voltage_ground(folder)
% 从已归档的轮端电压固件遥测和摇杆指令复算最后一版的地面表现。
if nargin == 0
    folder = fullfile(fileparts(fileparts(mfilename('fullpath'))),'measurements');
end
base = '2026-12-06-voltage-ground';
tmp = tempname; mkdir(tmp);
cleanup = onCleanup(@() rmdir(tmp,'s'));
files = gunzip(fullfile(folder,[base '.csv.gz']),tmp);
d = readtable(files{1},TextType='string');
repeat = d(d.trial=="confirmed" & d.maneuver=="rest" & d.elapsed_s>=0 & d.elapsed_s<=90,:);
d = d(d.trial=="selected",:);
fig = figure(Visible='off',Color='white',Position=[100 100 1090 700]);
tiles = tiledlayout(fig,2,2,TileSpacing='compact');
title(tiles,'电压型平衡控制 · 地面实测');
actions = ["rest","long+","repeat+","turn"];
titles = ["摇杆回中后 90 秒","前后各 32.5 厘米","每 0.8 秒换向","原地左右转向"];
units = ["相对位移（毫米）","相对位移（厘米）","轮速（毫米/秒）","相对航向（度）"];
ends = [90,15.5,8.8,14];
for k=1:4
    q=d(d.maneuver==actions(k) & d.elapsed_s>=0 & d.elapsed_s<=ends(k),:);
    t=q.elapsed_s;
    m=2*pi*0.0263/4096;
    pos=(q.left_count+q.right_count)*m/2;
    v=sign(q.linear_axis).*max(abs(q.linear_axis)/1000-0.05,0)/0.95*0.60;
    v(v<0)=0.8*v(v<0);
    ax=nexttile(tiles); hold(ax,'on');
    if k==1
        y=1000*(pos-pos(1));
    elseif k==2
        y=100*(pos-pos(1)); target=100*cumtrapz(t,v);
    elseif k==3
        y=movmean(q.speed_mm_s,11); target=v*1000;
    else
        heading=(q.right_count-q.left_count)*m/0.1142;
        y=rad2deg(heading-heading(1));
        yaw=-sign(q.yaw_axis).*max(abs(q.yaw_axis)/1000-0.05,0)/0.95*2;
        target=rad2deg(cumtrapz(t,yaw));
    end
    if k==1
        plot(ax,t,y,LineWidth=1.3,DisplayName='首次测试');
        p=(repeat.left_count+repeat.right_count)*m/2;
        plot(ax,repeat.elapsed_s,1000*(p-p(1)),LineWidth=1.1,DisplayName='主控重启复测');
        legend(ax,Location='best');
    else
        plot(ax,t,y,LineWidth=1.3,DisplayName='轮编码器');
        plot(ax,t,target,'--',LineWidth=1.1,DisplayName='指令'); legend(ax,Location='best');
    end
    title(ax,titles(k)); xlabel(ax,'时间（秒）'); ylabel(ax,units(k)); grid(ax,'on');
end
set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei');
exportgraphics(fig,fullfile(folder,[base '.png']),Resolution=145); close(fig);
end
