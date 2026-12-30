function fig = plotDistrict()
%PLOTDISTRICT Compare service and charging for the same 100 demand streams.
root = fileparts(mfilename("fullpath"));
d = readtable(fullfile(root,"Results","District_days.csv"));
one = sortrows(d(d.Ports==20,:),"Seed");
two = sortrows(d(d.Ports==40,:),"Seed");
assert(isequal(one.Seed,two.Seed) && isequal(one.Requests,two.Requests))
fig = figure(Name="District comparison",Position=[40 40 960 610]);
theme(fig,"light")
fig.Color = "white";
tiles = tiledlayout(fig,2,1,TileSpacing="compact",Padding="compact");
day = 1:height(one);
for i = 1:2
    ax = nexttile(tiles);
    if i==1
        values = [one.Delivered two.Delivered];
        title(ax,"Deliveries by midnight out of 10,000 requests")
    else
        values = [one.Queued two.Queued];
        title(ax,"Flights that had to wait for a charger")
    end
    hold(ax,"on")
    plot(ax,day,values(:,1),".-",Color=[.82 .28 .04],LineWidth=1.2,MarkerSize=10)
    plot(ax,day,values(:,2),".-",Color=[0 .32 .76],LineWidth=1.2,MarkerSize=10)
    ax.FontSize = 12;
    ax.YGrid = "on";
    xlim(ax,[0 height(one)+1])
    if i==1
        ylim(ax,[8000 10000])
        legend(ax,["20 ports","40 ports"],Location="east",Box="off")
    else
        ylim(ax,[0 8000])
        xlabel(ax,"Paired trial (same orders and 100 aircraft)")
    end
end
end
