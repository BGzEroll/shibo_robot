function plot_large_stick(folder)
% 从实车编码器记录比较满杆松手和无回中的连续换向。
if nargin == 0
    folder = fullfile(fileparts(fileparts(mfilename('fullpath'))),'measurements');
end
base = '2026-12-06-large-stick';
tmp = tempname; mkdir(tmp);
cleanup = onCleanup(@() rmdir(tmp,'s'));
files = gunzip(fullfile(folder,[base '.csv.gz']),tmp);
d = readtable(files{1},TextType='string');
fig = figure(Visible='off',Color='white',Position=[100 100 1160 740]);
tl = tiledlayout(fig,2,2,TileSpacing='compact');
title(tl,'平衡车地面实测 · 大幅推杆、松杆与连续换向');
for panel=1:4
    ax=nexttile(tl); hold(ax,'on');
    if panel==3, maneuver="rev400"; elseif panel==4, maneuver="revFull"; else, maneuver="pulse600"; end
    first=true;
    for version=["baseline","adjusted"]
        q=d(d.action==maneuver & d.version==version,:);
        if isempty(q), continue; end
        if panel~=2
            q=q(q.series==q.series(end),:);
            q=q(q.trial==q.trial(end),:);
        end
        if version=="baseline"
            label='原版'; color=[0.00 0.45 0.74];
        else
            label='调整后'; color=[0.85 0.33 0.10];
        end
        t=q.elapsed_s;
        if panel==2
            trials=findgroups(q.series,q.trial);
            grid_s=0:0.01:1.65; curves=nan(max(trials),numel(grid_s));
            for n=1:max(trials)
                r=q(trials==n,:);
                off=find(diff(r.command_mm_s)<-500,1)+1;
                curves(n,:)=interp1(r.elapsed_s-r.elapsed_s(off),(r.distance_mm-r.distance_mm(off))/10,grid_s);
            end
            fill(ax,[grid_s fliplr(grid_s)],[min(curves,[],1) fliplr(max(curves,[],1))],color, ...
                FaceAlpha=0.12,EdgeColor='none',HandleVisibility='off');
            plot(ax,grid_s,median(curves,1),Color=color,LineWidth=1.6,DisplayName=label);
        else
            if first
                stairs(ax,t,q.command_mm_s/10,'--k',DisplayName='摇杆指令'); first=false;
            end
            plot(ax,t,movmean(q.speed_mm_s,11)/10,Color=color,LineWidth=1.4,DisplayName=label);
        end
    end
    grid(ax,'on'); legend(ax,Location='best');
    if panel==2
        xlabel(ax,'前进满杆松开后的时间（秒）'); ylabel(ax,'相对松杆点的位移（厘米）');
    else
        xlabel(ax,'时间（秒）'); ylabel(ax,'轮速（厘米/秒）');
    end
    titles=["满杆前推、松手，再满杆后拉","前进满杆松手后的位移 · 中位数及各次范围","每 0.6 秒直接换向，目标 ±40 厘米/秒","前后满杆连续换向三轮"];
    title(ax,titles(panel));
end
set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei');
exportgraphics(fig,fullfile(folder,[base '.png']),Resolution=145); close(fig);
end
