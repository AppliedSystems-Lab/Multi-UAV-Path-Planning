function [summary,sensitivity,daily] = compareBudapestInfrastructure(count)
%COMPAREBUDAPESTINFRASTRUCTURE Separate screening from matched holdout trials.
% The full 100-seed comparison exports the tables and the MATLAB figure.
arguments
    count (1,1) double {mustBeInteger,mustBePositive,mustBeLessThanOrEqual(count,100)} = 100
end
root = fileparts(mfilename('fullpath'));
cache = fullfile(root,'cache','budapest','infrastructure');
if ~isfolder(cache)
    mkdir(cache)
end
layouts = ["Reference","Central","Offset"];
nets = budapestDayNetwork(layouts);
for k = 2:numel(nets)
    assert(isequal(nets(k).Destination,nets(1).Destination) && isequal(nets(k).Pads,nets(1).Pads))
end
% Illustrative EUR per day for installed equipment, per launch for
% handling and per kWh at the battery. No market prices are implied.
rates = struct("Hub",100,"Aircraft",8,"Port",3,"Handling",0.30,"Energy",0.25);
designs = infrastructureDesigns();
train = 24000+(1:count);
fresh = 25000+(1:count);
outage = [3 17*3600 19*3600];
[screen,a] = evaluate("Screen",designs,train,[0 0 0],nets,layouts,cache,rates);
% Retain the reference and the winners within each geography at three
% valuations of an unserved order. Freeze this set before fresh demand.
keep = false(height(designs),1);
keep(1) = true;
for name = layouts
    idx = find(screen.Layout==name);
    for penalty = [1 10 100]
        [~,winner] = min(screen.Daily_EUR(idx)+penalty*screen.Loss(idx));
        keep(idx(winner)) = true;
    end
end
shortlist = designs(keep,:);
[normal,b] = evaluate("Fresh",shortlist,fresh,[0 0 0],nets,layouts,cache,rates);
[failed,c] = evaluate("Outage",shortlist,fresh,outage,nets,layouts,cache,rates);
summary = [screen;normal;failed];
daily = [a;b;c];
sensitivity = [infrastructureSensitivity(normal);infrastructureSensitivity(failed)];
if count==100
    folder = fullfile(root,'Results');
    plotInfrastructure(nets,summary,sensitivity,fullfile(folder,'figures','Budapest_Infrastructure.png'))
    writetable(summary,fullfile(folder,'Budapest_Infrastructure.csv'))
    writetable(daily,fullfile(folder,'Budapest_Infrastructure_Days.csv'))
    writetable(sensitivity,fullfile(folder,'Budapest_Infrastructure_Sensitivity.csv'))
end
end

function [summary,daily] = evaluate(stage,designs,seeds,outage,nets,layouts,cache,rates)
rows = cell(height(designs),1);
logs = rows;
for i = 1:height(designs)
    d = designs(i,:);
    net = nets(layouts==d.Layout);
    t = infrastructureTrials(net,d,seeds,outage,cache);
    fixed = rates.Hub*size(net.Hubs,1)+rates.Aircraft*d.Aircraft+rates.Port*d.Ports;
    t.Daily_EUR = fixed+rates.Handling*t.Launched+rates.Energy*t.Energy_kWh;
    t.Loss = t.Unserved+0.25*(t.Delivered-t.OnTime);
    t.Score_EUR = t.Daily_EUR+10*t.Loss;
    if i==1
        reference = t;
    end
    % Use paired differences, not independent samples of individual orders.
    delta = t.Score_EUR-reference.Score_EUR;
    half = 1.96*std(delta)/sqrt(height(t));
    if height(t)==1
        half = NaN;
    end
    d.Stage = stage;
    d = movevars(d,"Stage","Before","Factor");
    logs{i} = [repmat(d,height(t),1) t];
    metrics = ["Delivered","OnTime","Unserved","UrgentDelivered","UrgentOnTime", ...
        "UrgentResponse_s","WorstPad_pct","MeanWait_s","Energy_kWh","Queued", ...
        "Queue_min","Daily_EUR","Loss","Score_EUR"];
    avg = array2table(mean(t{:,metrics},1),VariableNames=metrics);
    avg.EUR_perDelivery = sum(t.Daily_EUR)/sum(t.Delivered);
    avg.Coverage_pct = 100*sum(t.Delivered)/sum(t.Delivered+t.Unserved);
    avg.MinGap_m = min(t.Minimum_m);
    avg.Delta_EUR = mean(delta);
    avg.Lower95 = mean(delta)-half;
    avg.Upper95 = mean(delta)+half;
    rows{i} = [d avg];
    fprintf("%s %d/%d  %s  %d UAVs  %d ports  %.2f delivered  %.2f EUR/day with penalties\n", ...
        stage,i,height(designs),d.Layout,d.Aircraft,d.Ports,avg.Delivered,avg.Score_EUR)
end
summary = vertcat(rows{:});
daily = vertcat(logs{:});
end
