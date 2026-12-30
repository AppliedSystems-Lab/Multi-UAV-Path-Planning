function rows = infrastructureTrials(net,design,seeds,outage,cache)
%INFRASTRUCTURETRIALS Score matched orders and checkpoint one design at a time.
% Keep the price model outside the cache so repricing needs no new flights.
key = struct("Network",rmfield(net,'Validator'),"Design",design,"Seeds",seeds, ...
    "Outage",outage,"Version",version);
root = fileparts(fileparts(mfilename('fullpath')));
files = ["budapestDayOrders","runBudapestDay","private/infrastructureTrials"];
key.Source = arrayfun(@(f) string(fileread(fullfile(root,f+".m"))),files);
file = fullfile(cache,design.Layout+"-"+design.Aircraft+"-"+design.Ports+ ...
    "-"+seeds(1)+"-"+numel(seeds)+"-"+outage(1)+".mat");
if isfile(file)
    saved = load(file);
    if isequaln(saved.key,key)
        rows = saved.rows;
        return
    end
end
values = zeros(numel(seeds),16);
for j = 1:numel(seeds)
    [r,o] = runBudapestDay(net,seeds(j),AircraftPerHub=design.Aircraft/5, ...
        PortsPerHub=design.Ports/5,HubOutage=outage);
    assert(isequal(o(:,1:7),budapestDayOrders(seeds(j))),"The workload changed.")
    assert(r.MapViolations==0 && r.SeparationViolations==0 && r.ReserveFailures==0)
    done = o.Status=="delivered";
    urgent = done & o.Urgent;
    pad = net.Destination(o.Route);
    demand = accumarray(pad,1,[size(net.Pads,1) 1]);
    served = accumarray(pad,double(done),size(demand));
    coverage = served(demand>0)./demand(demand>0);
    values(j,:) = [seeds(j) r.Launched r.Delivered r.OnTime r.Unserved ...
        r.UrgentDelivered r.UrgentOnTime mean(o.Dropoff_s(urgent)-o.Arrival_s(urgent)) ...
        100*min(coverage) r.MeanWait_s r.Energy_kWh r.Queued r.Queue_min ...
        r.Minimum_m r.SeparationRejections r.PeakBooked];
end
rows = array2table(values,VariableNames=["Seed","Launched","Delivered","OnTime", ...
    "Unserved","UrgentDelivered","UrgentOnTime","UrgentResponse_s","WorstPad_pct", ...
    "MeanWait_s","Energy_kWh","Queued","Queue_min","Minimum_m","SeparationRejections","PeakBooked"]);
temp = [tempname(cache) '.mat'];
save(temp,'key','rows')
movefile(temp,file,'f')
end
