function comparisons = verifyFleetEvents()
%VERIFYFLEETEVENTS Match event mode against detailed Budapest shifts.
% Include the original three-UAV fixture, a fresh seed and a charger outage.
[s,sv] = budapestDeliveryScenario();
xy = [s.Depot_m(1:2);-10 -70;50 -70;-50 -70;30 -70];
homes = [xy repmat(s.Depot_m(3),5,1)];
seeds = [42 48 49];
sizes = [3 5 5];
rows = cell(3,1);
for i = 1:numel(seeds)
    [requests,sites] = budapestDeliveryRequests(s,Seed=seeds(i));
    args = {s,sv,requests,sites,homes(1:sizes(i),:)};
    if i==3
        hub = chargingHub("Depot",1:5,2,Outages_s=[600 900 0]);
        args = [args {'Hubs',hub,'Policy','deadline-first','CruiseSpeed',[8;7;6;8;7]}]; %#ok<AGROW>
    end
    [events,timing] = runDeliveryShift(args{:},Mode="events");
    [audit,replay] = replayFleetEvents(events,args{:});
    o = events.Orders;
    assert(timing.Reused>0 && audit.Conflicts>0)
    if i==1
        assert(events.Summary.Delivered==9 && events.Summary.OnTime==7 && ...
            abs(events.Minimum_m-20.9004464872604)<1e-8)
    elseif i==3
        assert(~isempty(events.Charging))
    end
    rows{i} = [table(seeds(i),sizes(i),i==3,events.Summary.Delivered, ...
        height(replay.Unresolved),height(replay.Close),events.Minimum_m, ...
        mean(o.Dropoff_s-o.Arrival_s,"omitnan"),timing.Reused, ...
        VariableNames=["Seed","Aircraft","Outage","Delivered","Unresolved", ...
        "ClosePairs","Minimum_m","MeanResponse_s","Reused"]) audit(:,1:6)];
end
comparisons = vertcat(rows{:});
end
