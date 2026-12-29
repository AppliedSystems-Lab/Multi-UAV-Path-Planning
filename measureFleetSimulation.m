function [row,replay] = measureFleetSimulation(count,seed)
%MEASUREFLEETSIMULATION Profile a matched pair of headless Budapest shifts.
% Start a fresh MATLAB process for each fleet size for comparable peaks.
arguments
    count (1,1) double {mustBeInteger,mustBePositive,mustBeLessThanOrEqual(count,50)}
    seed (1,1) double {mustBeNonnegative,mustBeInteger} = 42
end
[s,sv] = budapestDeliveryScenario();
[requests,sites] = budapestDeliveryRequests(s,Seed=seed);
homes = homePads(s.Depot_m(3),count);
% Warm both paths with a different order. No route cache survives a shift.
[demo,locations] = budapestDeliveryRequests(s);
for mode = ["detailed","events"]
    runDeliveryShift(s,sv,demo(1,:),locations,homes(1,:),Mode=mode);
end
before = processPeak();
clock = tic;
[events,timing] = runDeliveryShift(s,sv,requests,sites,homes,Mode="events");
elapsed = toc(clock);
peak = processPeak();
storage = whos("events");
[audit,replay] = replayFleetEvents(events,s,sv,requests,sites,homes);
% Sensor monitoring is a separate detailed experiment. Profile the same
% 40 delayed observations on the first flight, outside both shift timers.
[seconds,replay.Monitor] = sensorReplay(replay.Detailed);
row = [table(count,seed,height(requests),events.Summary.Delivered, ...
    nnz(events.Aircraft.Busy_s>0),elapsed,timing.Planning_s,timing.Separation_s, ...
    timing.Logging_s,timing.Reused,before,peak,storage.bytes/2^20,seconds, ...
    VariableNames=["Aircraft","Seed","Requests","Delivered","AircraftUsed","Events_s", ...
    "Planning_s","Separation_s","Logging_s","Reused","BeforePeak_MiB", ...
    "Peak_MiB","Result_MiB","SensorReplay_s"]) audit];
row.Speedup = row.Detailed_s/row.Events_s;
end

function peak = processPeak()
peak = NaN;
if ispc
    process = System.Diagnostics.Process.GetCurrentProcess();
    peak = double(process.PeakWorkingSet64)/2^20;
end
end

function [seconds,events] = sensorReplay(detail)
trips = sortrows(detail.Orders(isfinite(detail.Orders.Launch_s),:),"Launch_s");
trip = trips(1,:);
k = find(detail.Aircraft.UAV==trip.UAV);
p = detail.Profiles(k);
flight = struct("Profiles",p,"Acceleration",2,"ArrivalTimes",trip.Landing_s);
received = trip.Dropoff_s+(-20:0.5:-0.5)';
sample = received-0.25;
velocity = repmat([1 0 0],numel(sample),1);
location = statesAt(p,trip.Dropoff_s)+(sample-trip.Dropoff_s).*velocity;
reports = table(sample,received,location,velocity,VariableNames= ...
    ["Sample_s","Received_s","Position_m","Velocity_mps"]);
clock = tic;
events = monitorFinalLeg(flight,1,reports,trip.Launch_s,10,4);
seconds = toc(clock);
assert(height(events)==40 && any(events.Alert))
end

function homes = homePads(up,count)
% Nested subsets of the same 18 m grid, checked against both pickup routes.
% Spread the first ten across the footprint before adding adjacent pads.
xy = [-78 -96;-60 -96;-42 -96;-78 -78;-60 -78;-42 -78;-24 -78;12 -78;30 -78;48 -78; ...
    -60 -60;-42 -60;-24 -60;-6 -60;12 -60;30 -60;48 -60;-24 -42;-6 -42;12 -42; ...
    48 -42;-24 -24;-6 -24;12 -24;48 -24;-24 -6;-6 -6;12 -6;48 -6;-24 12; ...
    -6 12;12 12;-24 30;-6 30;12 30;-24 48;-6 48;12 48;30 48;48 48; ...
    -24 66;-6 66;12 66;48 66;-24 84;-6 84;12 84;48 84;30 102;48 102];
order = reshape(reshape(1:50,5,[])',[],1);
homes = [xy(order(1:count),:) repmat(up,count,1)];
end
