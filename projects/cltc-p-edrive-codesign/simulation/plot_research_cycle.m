function plot_research_cycle(t,d,folder)
fig = figure('Visible','off','Color','white','Position',[30 30 1120 740]);
done = onCleanup(@()close(fig)); %#ok<NASGU>
layout = tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
title(layout,'CLTC-P 电驱动协同设计算例','FontSize',16);
x = t.intervalEnd_s;
nexttile; plot(x,t.speed_kph,'Color',[.12 .37 .55]); grid on;
xlabel('时间 / s'); ylabel('车速 / (km/h)'); title('轮端任务');
nexttile; plot(x,[t.windingHot_C,t.magnet_C,t.oil_C,t.bearingHot_C],'LineWidth',1.2); grid on;
xlabel('时间 / s'); ylabel('温度 / °C'); legend('绕组热点','永磁体','油池','最热轴承','Location','northwest');
title('基准结构关键温度');
nexttile;
dt = t.intervalEnd_s(1);
energy = sum([t.copper_W,t.statorYoke_W+t.statorTooth_W,t.rotorYoke_W+t.rotorPole_W, ...
    t.magnet_W,t.mesh1_W+t.mesh2_W,t.bearing_W,t.churning_W])*dt/3600;
bar(1:7,energy,'FaceColor',[.18 .48 .55]); xticks(1:7);
xticklabels({'铜','定子铁','转子铁','永磁体','啮合','轴承','搅油'}); grid on;
ylabel('损耗电量 / Wh'); title('基准结构分项损耗');
nexttile; feasible = d.dynamicOil & d.feasible;
scatter(d.systemMass_kg(feasible),d.kWh_per_100km(feasible),40,d.emScore(feasible),'filled');
hold on; front = d.dynamicOil & d.pareto;
scatter(d.systemMass_kg(front),d.kWh_per_100km(front),90,'ko','LineWidth',1.4);
grid on; xlabel('总成质量 / kg'); ylabel('电机端电耗 / (kWh/100 km)');
cb = colorbar; cb.Label.String = '综合电磁得分（越高越好）';
title('动态油温可行设计，黑圈为三目标非支配解');
exportgraphics(fig,fullfile(folder,'研究算例.png'),'Resolution',150);
end
