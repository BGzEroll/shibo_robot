function plot_floor_run(folder)
% 输入为实车地面试验的 50 Hz 遥测和分段指令记录。
if nargin == 0
    folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'measurements');
end
data = readtable(fullfile(folder,'2026-12-06-floor-run.csv'),TextType='string');
fig = figure(Visible='off',Color='white',Position=[100 100 1120 680]);
tiles = tiledlayout(fig,2,2,TileSpacing='compact',Padding='compact');
title(tiles,'双轮地面实测');
labels = ["长距离往返","连续三次往返","原地左右转向"];
trials = ["long","shuttle","turn"];
for k = 1:3
    ax = nexttile(tiles);
    q = data(startsWith(data.trial,trials(k)),:);
    if k == 3
        wanted = q.target_deg; actual = q.wheel_deg; unit = '相对航向（度）';
    else
        wanted = q.target_mm/10; actual = q.wheel_mm/10; unit = '相对位置（厘米）';
    end
    plot(ax,q.time_s,wanted,'--',q.time_s,actual,'-',LineWidth=1.4);
    ylabel(ax,unit); xlabel(ax,'时间（秒）'); title(ax,labels(k));
    names = {'指令累计值','轮编码器实测'};
    if k == 3
        hold(ax,'on'); plot(ax,q.time_s,q.gyro_deg,':',LineWidth=1.5);
        names{end+1} = '陀螺仪积分';
    end
    legend(ax,names,Location='best'); grid(ax,'on');
end
ax = nexttile(tiles); hold(ax,'on');
for label = ["hold","rest","center"]
    q = data(data.trial==label,:);
    plot(ax,q.time_s,q.wheel_mm,LineWidth=1.3);
end
legend(ax,{'调整前','调整后，画面偏左','调整后，画面中央'},Location='best'); grid(ax,'on');
xlabel(ax,'时间（秒）'); ylabel(ax,'相对起点位移（毫米）'); title(ax,'零指令平衡');
set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei');
exportgraphics(fig,fullfile(folder,'2026-12-06-floor-run.png'),Resolution=135);
close(fig);
end
