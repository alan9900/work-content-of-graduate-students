function links = export_gearbox_network(p,folder)
% Recover the actual linear conductance operator at two prescribed speeds.
% At fixed shaft speed the heat-flux equations are exactly linear in temperature.
names = ["InputShaft";"IntermediateShaft";"OutputShaft";"Bearing1";"Bearing2"; ...
    "Bearing3";"Bearing4";"Bearing5";"Bearing6";"Sump";"GearCase";"Air";"MotorCase"];
rest = conductance(p,0); run = conductance(p,3000);
[a,b] = find(triu(-run,1)>0); row = sub2ind(size(run),a,b);
links = table(names(a),names(b),-rest(row),-1./rest(row),-run(row),-1./run(row), ...
    'VariableNames',{'node_a','node_b','G_still_W_per_K','R_still_K_per_W', ...
    'G_3000_motor_rpm_W_per_K','R_3000_motor_rpm_K_per_W'});
writetable(links,fullfile(folder,'thermal_links.csv'));
matrix = array2table(run,'VariableNames',cellstr(names),'RowNames',cellstr(names));
writetable(matrix,fullfile(folder,'thermal_K_3000_motor_rpm.csv'),'WriteRowNames',true);

labels = {'输入轴','中间轴','输出轴','轴承 1','轴承 2','轴承 3','轴承 4', ...
    '轴承 5','轴承 6','油池','箱体','环境','电机壳体'};
value = triu(-run,1); fig = figure('Visible','off','Color','w','Position',[60 60 920 735]);
cleanup = onCleanup(@() close(fig));
ax=axes(fig); img=imagesc(ax,value); img.AlphaData=value>0;
ax.Color=[.95 .96 .97]; ax.FontName='Microsoft YaHei'; ax.FontSize=11;
ax.XTick=1:13; ax.YTick=1:13; ax.XTickLabel=labels; ax.YTickLabel=labels;
xtickangle(ax,38); axis(ax,'image'); hold(ax,'on');
lineColors = [linspace(.75,.07,100)' linspace(.89,.34,100)' linspace(.90,.47,100)'];
colormap(ax,lineColors); clim(ax,[0 ceil(max(value,[],'all'))]);
for j=1:numel(a)
    g = value(a(j),b(j)); ink = [0.07 0.17 0.20]; if g>8, ink = [1 1 1]; end
    text(ax,b(j),a(j),sprintf('%.1f',g),'HorizontalAlignment','center','Color',ink,'FontSize',10);
end
bar=colorbar(ax); bar.Label.String='支路热导（W/K）'; bar.Label.FontName='Microsoft YaHei';
title(ax,{'减速器 11 个热节点与 2 个边界的直接传热连接', ...
    '电机 3,000 r/min · 每对连接显示一次 · 空白为无直接支路'},'FontName','Microsoft YaHei');
exportgraphics(fig,fullfile(folder,'热网络连接与热导.png'),'Resolution',155);
end

function K = conductance(p,motorRPM)
K = zeros(13,13); wheelRPM = motorRPM/prod(p.ratio);
for j=1:13
    T = zeros(13,1); T(j)=1;
    p.ambient_C=T(12);
    [rate,boundary] = gearbox_thermal_rate(zeros(11,1),T(1:11),wheelRPM,T(13),p);
    K(:,j)=[-p.capacity.*rate;-boundary];
end
assert(norm(K-K',inf)<1e-10 && norm(sum(K,2),inf)<1e-10);
assert(all(diag(K)>=0) && all(K-diag(diag(K))<=1e-10,'all'));
assert(min(eig(K(1:11,1:11)))>=-1e-10);
end
