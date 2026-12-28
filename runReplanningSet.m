function [t,logs] = runReplanningSet(seedBase)
%RUNREPLANNINGSET Replay 100 matched flights without regenerating the map
% or changing the disturbances between the connected and outage cases.
arguments
    seedBase (1,1) double {mustBeInteger,mustBeNonnegative,mustBeFinite}
end
[t,logs,ctx] = replayObstacleTrial(1:100,SeedBase=seedBase,Respond=true,Recover=true);
assert(isequal(t.Seed,(10001:10100)') && isequal(t.ObstacleSeed,seedBase+(1:100)'))
options = ctx.Options;
options.Outage = [0 5];
rows = cell(height(t),1);
for i = 1:height(t)
    [rows{i},logs(i).Outage] = scoreRecovery(logs(i),t(i,:),ctx.Validator, ...
        ctx.Threshold,ctx.Margin,options);
end
outage = vertcat(rows{:});
outage.Properties.VariableNames = replace(string(outage.Properties.VariableNames),"Recovery","Outage");
outage = renamevars(outage,"DroppedReports","OutageDroppedReports");
t = [t outage];
end
