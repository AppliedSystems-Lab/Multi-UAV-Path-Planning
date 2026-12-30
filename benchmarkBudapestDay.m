function [days,stats,example] = benchmarkBudapestDay(seeds,options)
%BENCHMARKBUDAPESTDAY Run the pilot, then checkpoint each independent day.
% benchmarkBudapestDay() reproduces the published 100-day study.
% benchmarkBudapestDay(24001:24003) runs a subset without replacing results.
arguments
    seeds (1,:) double {mustBeNonempty,mustBeInteger,mustBeNonnegative,mustBeLessThan(seeds,4294967296)} = 24001:24100
    options.Resume (1,1) logical = true
end
assert(numel(unique(seeds))==numel(seeds),"Use distinct seeds for independent days.")
root = fileparts(mfilename('fullpath'));
cache = fullfile(root,'cache','budapest','days');
if ~isfolder(cache)
    mkdir(cache)
end
study = tic;
env = dayEnvironment();
timer = tic;
net = budapestDayNetwork();
env.Setup_s = toc(timer);
env.BoundsEN_m = net.Map;
env.BuildingsSHA256 = net.BuildingSHA256;
env.HubsENU_m = net.Hubs;
env.PadsENU_m = net.Pads;
env.CruiseUp_m = net.Scenarios(1).CruiseUp_m;
env.DestinationByRoute = net.Destination;
env.Step_s = net.Step;
env.Port_W = net.Power;
env.Turnaround_s = net.Turnaround;
env.Reserve_Wh = net.Reserve;
env.Battery = net.Battery;
env.Margin_m = net.Margin;
env.Seeds = seeds;
[pilot,small] = runBudapestDay(net,9000,Requests=100,Duration_s=3600, ...
    AircraftPerHub=2,PortsPerHub=1);
timer = tic;
replayBudapestDay(net,pilot,small);
pilot.Replay_s = toc(timer);
pilot.Peak_MiB = peakMemory();
fprintf("Pilot delivered %d of %d orders. Network setup took %.2f s.\n", ...
    pilot.Delivered,pilot.Requests,env.Setup_s)

% Only reuse completed days under the same network, machine and model.
key.Environment = rmfield(env,{'Seeds','Setup_s'});
key.Network = rmfield(net,'Validator');
files = ["budapestDayOrders","runBudapestDay","replayBudapestDay", ...
    "runDeliveryMission","estimateDeliveryEnergy","private/closestApproach","private/statesAt"];
key.Source = arrayfun(@(f) string(fileread(fullfile(root,f+".m"))),files);
rows = cell(numel(seeds),1);
worst = Inf;
reused = 0;
errors = strings(numel(seeds),1);
for j = 1:numel(seeds)
    seed = seeds(j);
    file = fullfile(cache,"day-"+seed+".mat");
    try
        resume = false;
        if options.Resume && isfile(file)
            data = load(file);
            resume = isequaln(data.key,key) && data.row.Seed==seed;
        end
        if resume
            reused = reused+1;
            row = data.row;
            orders = data.orders;
            trace = data.trace;
        else
            [row,orders] = runBudapestDay(net,seed);
            timer = tic;
            trace = replayBudapestDay(net,row,orders);
            row.Replay_s = toc(timer);
            row.Peak_MiB = peakMemory();
            temp = [tempname(cache) '.mat'];
            save(temp,'key','row','orders','trace')
            movefile(temp,file,'f')
        end
        rows{j} = row;
        if j==1 || row.Minimum_m<worst
            worst = row.Minimum_m;
            example = struct("Seed",seed,"Orders",orders,"Trace",trace);
        end
    catch err
        errors(j) = string(err.message);
        fprintf(2,"Day %d failed. %s\n",seed,err.message)
    end
    if mod(j,10)==0 || j==numel(seeds)
        fprintf("%d/%d days processed, %d resumed.\n",j,numel(seeds),reused)
    end
end
bad = errors~="";
if any(bad)
    failures = table(seeds(bad)',errors(bad),VariableNames=["Seed","Error"]);
    writetable(failures,fullfile(cache,'failures.csv'))
    error("UAV:Day:Incomplete","%d days failed. See %s. Completed days are saved.",nnz(bad),cache)
end
days = vertcat(rows{:});
stats = dayIntervals(days);
if isequal(seeds,24001:24100)
    folder = fullfile(root,'Results');
    env.ExampleSeed = example.Seed;
    env.Completed = height(days);
    env.Failed = nnz(bad);
    env.Resumed = reused;
    env.Duration_s = days.Duration_s(1);
    env.Requests = days.Requests(1);
    env.Urgent = days.Urgent(1);
    env.Aircraft = days.Aircraft(1);
    env.Ports = days.Ports(1);
    env.Study_s = toc(study);
    env.Peak_MiB = peakMemory();
    env.Pilot = table2struct(pilot);
    plotBudapestDay(net,days,example,fullfile(folder,'figures','Budapest_Day.png'))
    writetable(days,fullfile(folder,'Budapest_Days.csv'))
    writetable(stats,fullfile(folder,'Budapest_Day_Intervals.csv'))
    writetable(example.Orders,fullfile(folder,'Budapest_Day_Orders.csv'))
    writetable(example.Trace,fullfile(folder,'Budapest_Day_Encounter.csv'))
    writelines(string(jsonencode(env,PrettyPrint=true)),fullfile(folder,'Budapest_Day.json'))
end
end

function peak = peakMemory()
peak = NaN;
if ispc
    process = System.Diagnostics.Process.GetCurrentProcess();
    peak = double(process.PeakWorkingSet64)/2^20;
end
end

function stats = dayIntervals(days)
% Approximate 95% confidence intervals for the mean across independent
% days. Do not treat 200,000 requests sharing queues as independent.
metrics = ["Delivered","Unserved","OnTime","UrgentDelivered","UrgentOnTime", ...
    "Throughput_h","MeanWait_s","Energy_kWh","Queue_min","Queued","PeakBooked"];
values = days{:,metrics};
avg = mean(values,1);
half = 1.96*std(values,0,1)/sqrt(height(days));
if height(days)==1
    half(:) = NaN;
end
stats = table(metrics',avg',(avg-half)',(avg+half)',min(values,[],1)',max(values,[],1)', ...
    VariableNames=["Metric","Mean","Lower95","Upper95","Minimum","Maximum"]);
end
