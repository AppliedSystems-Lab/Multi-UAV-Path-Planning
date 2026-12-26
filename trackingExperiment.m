function result = trackingExperiment(routes,validator,timing,wind,fleet,speed,accel,turnRate)
%TRACKINGEXPERIMENT Separate the effect of extra observations from rerouting.
margin = 4; % metres beyond the already inflated map
[extra,~,~,~,result.Survey] = budapestSurvey(CrossPasses=true);
space = validator.StateSpace;
[map,coverage] = combineSurveyMaps(validator.Map,extra,space.StateBounds(1:3,:));
sv = validatorOccupancyMap3D(space,Map=map,ValidationDistance=validator.ValidationDistance);
revised = cellfun(@(p) trackingAwareRoute(p,sv,margin),routes,UniformOutput=false);
% Verify the new geometry also admits a timing-robust schedule. Do not
% silently fall back to a nominal departure if the search fails.
schedule = scheduleThreeUAVs(revised,speed,fleet.Threshold,fleet.MaxTotalDelay, ...
    Acceleration=accel,TurnRate=turnRate,DepartureError=fleet.DepartureError, ...
    SpeedError=fleet.SpeedError);
if isempty(schedule.After)
    error("UAV:Tracking:NoSchedule","The revised routes exceed the departure delay budget.")
end
% Count unique cells on the same original corridor for both surveys.
centers = corridorCells(routes,validator.Map,margin);
coverage.CorridorVoxels = size(centers,1);
coverage.CorridorUnknownBefore = nnz(checkOccupancy(validator.Map,centers)==-1);
coverage.CorridorUnknownAfter = nnz(checkOccupancy(map,centers)==-1);
newCells = corridorCells(revised,map,margin);
if any(checkOccupancy(map,newCells)~=0)
    error("UAV:Tracking:Clearance","Revised corridor includes non-free map cells.")
end

surveyOnly = runWindTrials(routes,timing,fleet.Threshold,accel,turnRate,sv);
matched = timing(:,["Trial","Speed_mps","RobustDeparture_s","RobustMin_m","RobustFinish_s"]);
matched.ReferenceDurations_s = timing.RobustFinish_s-timing.RobustDeparture_s;
launch = schedule.After.Delays+timing.Error_s;
matched.RobustDeparture_s = launch-min(launch,[],2);
for i = 1:height(matched)
    f = evaluateConstrainedSchedule(revised,matched.RobustDeparture_s(i,:), ...
        matched.Speed_mps(i,:),accel,turnRate);
    matched.RobustMin_m(i) = f.Minimum;
    matched.RobustFinish_s(i) = max(f.ArrivalTimes);
end
after = runWindTrials(revised,matched,fleet.Threshold,accel,turnRate,sv);
if ~isequal(wind.Trial,after.Trial) || ~isequal(wind.Speed_mps,after.Speed_mps) || ...
        ~isequal(wind.Seed,after.Seed)
    error("UAV:Tracking:Mismatch","The wind and timing trials must match row for row.")
end
comparison = matched(:,["Trial","Speed_mps","ReferenceDurations_s"]);
comparison.Seed = after.Seed;
comparison.OriginalDeparture_s = timing.RobustDeparture_s;
comparison.RevisedDeparture_s = matched.RobustDeparture_s;
comparison.OriginalFinish_s = timing.RobustFinish_s;
comparison.RevisedFinish_s = matched.RobustFinish_s;
comparison.OriginalMin_m = wind.CombinedMin_m;
comparison.RevisedMin_m = after.CombinedMin_m;
comparison.RevisedViolation = after.CombinedViolation;
comparison.RevisedPeakError_m = after.PeakError_m;
comparison.OriginalInvalid = wind.CombinedInvalid;
comparison.SurveyOnlyInvalid = surveyOnly.CombinedInvalid;
comparison.RevisedInvalid = after.CombinedInvalid;
comparison.RevisedUnknown = after.CombinedUnknown;
comparison.RevisedOccupied = after.CombinedOccupied;
result.Map = map;
result.Margin = margin;
result.Coverage = coverage;
result.Routes = revised;
result.Fleet = schedule;
result.Trials = comparison;
result.Wind = after;
result.SurveyOnly = surveyOnly;
end

function cells = corridorCells(routes,map,margin)
parts = {};
for k = 1:numel(routes)
    p = routes{k};
    for j = 1:size(p,1)-1
        parts{end+1} = legVoxels(map,p(j,:),p(j+1,:),margin); %#ok<AGROW>
    end
end
cells = unique(vertcat(parts{:}),"rows");
end
