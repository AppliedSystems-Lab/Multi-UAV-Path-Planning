function [observe,events] = fleetDisruptions(scenario)
%FLEETDISRUPTIONS Separate the dispatcher feed from the scoring history.
% Each horizontal disk covers the entire column. End times are exclusive.
arguments
    scenario (1,1) string {mustBeMember(scenario, ...
        ["Clear","Wind","Position","Reports","Link","Combined"])}
end
events = table(["Wind";"Position";"Reports";"Link"], ...
    [630;690;720;995],[765;860;930;1175], ...
    [44 3;30 -5;20 18;-15 -55],[21;32;25;60], ...
    [-0.15 -0.5;0 0;0 0;0 0], ...
    VariableNames=["Kind","Start_s","End_s","Center_m","Radius_m","Velocity_mps"]);
if scenario~="Combined"
    events = events(events.Kind==scenario,:);
end
observe = @(now) observations(events,now);
end

function feed = observations(events,now)
% Wind and position monitors deliver the previous 5 s sample. A missed
% heartbeat is visible immediately, but conveys no outage duration.
heartbeat = ismember(events.Kind,["Reports","Link"]);
sample = 5*floor(now/5)-5*double(~heartbeat);
seen = sample>=events.Start_s & sample<events.End_s;
e = events(seen,:);
sample = sample(seen,:);
elapsed = sample-e.Start_s;
center = e.Center_m+elapsed.*e.Velocity_mps;
age = now-sample;
missed = heartbeat(seen,:);
age(missed) = age(missed)+elapsed(missed)+5;
% The last clear radar sweep is usable for one missed packet. No new
% launch command can be sent through a failed communications relay.
block = e.Kind~="Reports" | age>=10;
feed = table(e.Kind,center,e.Radius_m,age,missed,block, ...
    VariableNames=["Kind","Center_m","Radius_m","Age_s","Stale","Block"]);
end
