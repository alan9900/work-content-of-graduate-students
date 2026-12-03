function figureFile = plot_leaf2012_cltcp_results(folder)
%PLOT_LEAF2012_CLTCP_RESULTS Plot the exported one-second CLTC-P results.
root = fileparts(mfilename('fullpath'));
if nargin==0, folder = fullfile(root,'results','LEAF2012','CLTC-P_electrothermal'); end
data = readtable(fullfile(folder,'CLTC-P_electrothermal_1s.csv'));
assert(isequal(data.time_s,(0:1800)'),'Expected the complete CLTC-P trace.');
minutes = data.time_s/60;

fig = figure('Visible','off','Color','white','Position',[100 100 1000 850]);
closeFigure = onCleanup(@()close(fig));
layout = tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
title(layout,'EM61 在 CLTC-P 下的电磁热响应');

ax(1) = nexttile(layout);
plot(ax(1),minutes,data.speed_ref_kph,'Color',[.60 .64 .68],'LineWidth',1.7);
hold(ax(1),'on');
plot(ax(1),minutes,data.speed_kph,'Color',[.09 .31 .49],'LineWidth',1);
ylabel(ax(1),'车速 (km/h)');
legend(ax(1),{'目标车速','仿真车速'},'Location','northoutside','NumColumns',2);

ax(2) = nexttile(layout);
loss_kW = [data.copper_loss_W data.stator_iron_loss_W data.rotor_iron_loss_W data.magnet_loss_W]/1000;
colors = [.67 .32 .20; .18 .37 .56; .12 .48 .44; .61 .48 .15];
colororder(ax(2),colors);
area(ax(2),minutes,loss_kW,'LineStyle','none');
ylabel(ax(2),'电机损耗 (kW)');
legend(ax(2),{'直流铜损','定子铁损','转子铁损','永磁体涡流损耗'}, ...
    'Location','northoutside','NumColumns',4);

ax(3) = nexttile(layout);
colororder(ax(3),colors([1 4 3 2],:));
plot(ax(3),minutes,[data.winding_hotspot_C data.winding_average_C ...
    data.magnet_C data.stator_yoke_C],'LineWidth',1.2);
ylabel(ax(3),'温度 (°C)');
xlabel(ax(3),'循环时间 (min)');
legend(ax(3),{'绕组热点','绕组平均','永磁体','定子轭'}, ...
    'Location','northoutside','NumColumns',4);

for panel = ax
    xlim(panel,[0 30]);
    xticks(panel,0:5:30);
    grid(panel,'on');
    xline(panel,[674 1367]/60,'--','Color',[.44 .48 .51],'HandleVisibility','off');
end

candidates = ["Microsoft YaHei","SimHei","Noto Sans CJK SC"];
font = candidates(ismember(candidates,string(listfonts)));
if ~isempty(font)
    set(findall(fig,'-property','FontName'),'FontName',char(font(1)));
end
figureFile = fullfile(folder,'CLTC-P_电磁热响应.png');
exportgraphics(fig,figureFile,'Resolution',200);
fprintf('Figure saved to %s\n',figureFile);
end
