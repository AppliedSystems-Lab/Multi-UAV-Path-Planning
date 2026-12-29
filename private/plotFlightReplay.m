function plotFlightReplay(traces,file)
%PLOTFLIGHTREPLAY Compare the two loaded gust cases on the same scales.
g = traces(3);
s = traces(4);
c = g.Input;
t = c.Time;
ink = [0.18 0.23 0.30];
blue = [0.00 0.40 0.68];
red = [0.78 0.26 0.11];
fig = figure(Visible="off",Position=[100 100 1180 710]);
cleanup = onCleanup(@() close(fig));
theme(fig,"light")
tiles = tiledlayout(fig,2,2,TileSpacing="compact",Padding="compact");
title(tiles,"Braking in a crosswind   |   1.5 kg payload",FontSize=17)
subtitle(tiles,"8 m/s northward gust from 15 to 19 s   ·   Brake command at 16 s   ·   Northbound diversion at 25 s")
nexttile
plan = plot(c.X(:,1),c.X(:,2),'--',Color=ink,LineWidth=1.5);
hold on
gust = plot(g.Position(:,1),g.Position(:,2),Color=blue,LineWidth=2);
limited = plot(s.Position(:,1),s.Position(:,2),Color=red,LineWidth=2);
uistack(plan,'top')
scatter(56,0,50,ink,"filled")
text(54,-4,"Planned stop",HorizontalAlignment="right")
title("Diversion viewed from above")
xlabel("East (m)")
ylabel("North (m)")
axis equal
xlim([-5 105])
ylim([-9 49])
legend([plan gust limited],"Planned","36 N per axis","8.1 N per axis",Location="northwest",Box="off")
grid on

nexttile
prediction = plot(t,g.PredictedError,'--',Color=ink,LineWidth=1.5);
hold on
gust = plot(t,g.ReplayError,Color=blue,LineWidth=2);
limited = plot(t,s.ReplayError,Color=red,LineWidth=2);
uistack(prediction,'top')
yline(4,':','4 m allowance',LineWidth=1.5)
title("Distance from the planned position")
xlabel("Time (s)")
ylabel("3D error (m)")
legend([prediction gust limited],"Wind prediction","36 N","8.1 N",Location="northeast",Box="off")
grid on

nexttile
plot(t,c.V(:,1),'--',Color=ink,LineWidth=2)
hold on
plot(t,g.Velocity(:,1),Color=blue,LineWidth=2)
plot(t,s.Velocity(:,1),Color=red,LineWidth=2)
xline(c.Command,':','Brake',LabelVerticalAlignment="bottom")
yline(0,':')
xlim([14 23])
title("Eastward speed during braking")
xlabel("Time (s)")
ylabel("East velocity (m/s)")
grid on

nexttile
plot(t,g.Delta_Wh,Color=blue,LineWidth=2)
hold on
plot(t,s.Delta_Wh,Color=red,LineWidth=2)
yline(0,'--',Color=ink)
title("Estimated energy above the phase model")
xlabel("Time (s)")
ylabel("Cumulative difference (Wh)")
grid on
exportgraphics(fig,file,Resolution=130)
end
