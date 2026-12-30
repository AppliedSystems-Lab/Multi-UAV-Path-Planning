function plotCityTransfer(views,summary,file)
%PLOTCITYTRANSFER Pair the mapped cruise layers with matched service metrics.
fig = figure(Visible="off",Position=[60 80 1150 675]);
cleanup = onCleanup(@() close(fig));
theme(fig,"light")
layout = tiledlayout(fig,2,2,Padding="compact",TileSpacing="compact");
names = ["Budapest","Pécs"];
colors = [0.04 0.39 0.49;0.81 0.31 0.09];
for k = 1:2
    ax = nexttile(layout);
    v = views(k);
    layer = v.Layer;
    imagesc(ax,layer.East,layer.North,layer.State,[-1 1])
    colormap(ax,[0.78 0.82 0.86;0.96 0.98 0.99;0.16 0.22 0.31])
    axis(ax,"xy","equal","tight")
    hold(ax,"on")
    for p = v.Profiles
        plot(ax,p.Position(:,1),p.Position(:,2),Color=colors(k,:),LineWidth=1.5)
    end
    scatter(ax,v.Hubs(:,1),v.Hubs(:,2),72,colors(k,:),"s","filled",MarkerEdgeColor="k")
    scatter(ax,v.Pads(:,1),v.Pads(:,2),52,"white","filled",MarkerEdgeColor="k",LineWidth=1.2)
    xlabel(ax,"East (m)")
    ylabel(ax,"North (m)")
    title(ax,names(k)+"  |  15 round trips")
    subtitle(ax,"Squares are hubs, circles are delivery pads")
end
fields = ["Unserved","MeanWait_s"];
titles = ["Orders still unserved at midnight","Wait from order to launch"];
units = ["Orders per day","Seconds per launch"];
for k = 1:2
    ax = nexttile(layout);
    values = reshape(summary.(fields(k)),[],2);
    b = bar(ax,values);
    for j = 1:2
        b(j).FaceColor = colors(j,:);
        text(ax,b(j).XEndPoints,b(j).YEndPoints,compose("%.1f",values(:,j)), ...
            HorizontalAlignment="center",VerticalAlignment="bottom")
    end
    ylim(ax,[0 1.25*max(values,[],'all')])
    xticklabels(ax,summary.Aircraft(1:3)+" / "+summary.Ports(1:3))
    xlabel(ax,"Drones / charging ports")
    ylabel(ax,units(k))
    title(ax,titles(k))
    grid(ax,"on")
    ax.XGrid = "off";
    box(ax,"off")
end
key = legend(ax,b,names,Orientation="horizontal",Box="off");
key.Layout.Tile = "south";
exportgraphics(fig,file,Resolution=150)
end
