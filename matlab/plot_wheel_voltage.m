function plot_wheel_voltage(folder)
% 独立上电细扫，速度用每段脉冲末尾 100 ms 均值。
if nargin == 0
    folder = fullfile(fileparts(fileparts(mfilename('fullpath'))),'measurements');
end
base = '2026-12-06-wheel-voltage-rack';
tmp = tempname; mkdir(tmp);
cleanup = onCleanup(@() rmdir(tmp,'s'));
files = gunzip(fullfile(folder,[base '.csv.gz']),tmp);
data = readtable(files{1},TextType='string');
data = data(data.sweep=="fine",:);
t = (data.time_us-data.time_us(1))/1e6;
fig = figure(Visible='off',Color='white',Position=[100 100 1020 480]);
tiles = tiledlayout(fig,1,2,TileSpacing='compact');
title(tiles,'双轮悬空扫压实测');
response = nexttile(tiles); hold(response,'on');
braking = nexttile(tiles); hold(braking,'on');
names = ["左轮","右轮"];
keys = ["left","right"];
for side = 1:2
    u = data.(keys(side)+"_mV")/1000;
    w = data.(keys(side)+"_mrad_s")/1000;
    indices = find(u~=0 & u~=[0;u(1:end-1)]);
    volts=unique(u(indices)); speed=zeros(size(volts));
    for j=1:numel(volts)
        starts=indices(u(indices)==volts(j)); samples=[];
        for start=starts'
            samples=[samples; w(t>=t(start)+0.40 & t<t(start)+0.50)];
        end
        speed(j)=mean(samples);
    end
    plot(response,volts,speed,'-o',DisplayName=names(side));
    stops=find(u==0 & [0;u(1:end-1)]==1);
    for stop=stops'
        q=t>=t(stop)-0.06 & t<=t(stop)+0.30;
        if data.enabled(stop), label="零电压制动"; else, label="卸力滑行"; end
        plot(braking,t(q)-t(stop),w(q),DisplayName=names(side)+" · "+label);
    end
end
grid(response,'on'); xlabel(response,'q 轴指令电压（伏）'); ylabel(response,'末段角速度（弧度/秒）');
title(response,'正反转与起转区间'); legend(response,Location='best');
grid(braking,'on'); xlabel(braking,'撤除 1 伏指令后的时间（秒）'); ylabel(braking,'轮速（弧度/秒）');
title(braking,'制动与滑行'); legend(braking,Location='best');
set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei');
exportgraphics(fig,fullfile(folder,[base '.png']),Resolution=145);
close(fig);
end
