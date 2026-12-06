function plot_balance_tracking(folder)
% 使用随实车录像归档的 100 Hz 主控遥测，速度曲线按 11 个采样点做滑动平均。
if nargin == 0
    folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'measurements');
end
base = '2026-12-06-balance-tracking';
tmp = tempname; mkdir(tmp);
cleanup = onCleanup(@() rmdir(tmp, 's'));
files = gunzip(fullfile(folder,[base '.csv.gz']),tmp);
d = readtable(files{1},TextType='string');
fig = figure(Visible='off',Color='white',Position=[100 100 1220 740]);
tiles = tiledlayout(fig,2,2,TileSpacing='compact',Padding='compact');
title(tiles,'平衡小车地面实测');
actions = ["hold","line+","repeat+","turn"];
titles = ["无指令平衡","前后各 25 厘米","每 0.8 秒换向","原地左右转向"];
units = ["相对位移（毫米）","轮速（毫米/秒）","轮速（毫米/秒）","偏航角速度（度/秒）"];
colors = [0.60 0.63 0.66; 0.05 0.40 0.65];
for k=1:4
    ax=nexttile(tiles); hold(ax,'on');
    for j=1:2
        versions=["base","final"];
        q=d(d.version==versions(j) & d.maneuver==actions(k),:);
        t=q.elapsed_s;
        if k==1
            q=q(t>=8 & t<28,:); t=q.elapsed_s-8;
            y=(q.left_count+q.right_count)*pi*0.0263/4096*1000;
            y=y-mean(y(1:min(20,end)));
        elseif k==4
            y=movmean(rad2deg(q.yaw_rate_mrad_s/1000),11);
            u=-sign(q.yaw_axis).*max(abs(q.yaw_axis)/1000-.05,0)/.95*rad2deg(2);
        else
            y=movmean(q.speed_mm_s,11);
            u=sign(q.linear_axis).*max(abs(q.linear_axis)/1000-.05,0)/.95*600;
            u(u<0)=.8*u(u<0);
        end
        plot(ax,t,y,'Color',colors(j,:),'LineWidth',1.3);
    end
    labels={'调整前','当前固件'};
    if k~=1
        stairs(ax,t,u,'--','Color',[.65 .29 .07],'LineWidth',1.2);
        labels{3}='指令';
    end
    grid(ax,'on'); xlabel(ax,'时间（秒）'); ylabel(ax,units(k));
    title(ax,titles(k)); legend(ax,labels,Location='best');
end
set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei');
exportgraphics(fig,fullfile(folder,[base '.png']),Resolution=145);
close(fig);
end
