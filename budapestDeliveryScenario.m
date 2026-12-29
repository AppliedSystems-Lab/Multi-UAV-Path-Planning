function [scenario,validator,info] = budapestDeliveryScenario(options)
%BUDAPESTDELIVERYSCENARIO Three virtual pads in the surveyed ENU volume.
% Up is measured from the survey reference, not from local terrain.
arguments
    options.Region (1,1) struct
end
if isfield(options,"Region")
    [map,h,~,~,info] = budapestSurvey(Region=options.Region);
    bounds = [info.Region.Bounds_m;h+5 h+80];
else
    [map,h,~,~,info] = budapestSurvey();
    bounds = [-180 180;-180 180;h+5 h+80];
end
space = stateSpaceSE3([bounds;inf(4,2)]);
validator = validatorOccupancyMap3D(space,Map=map,ValidationDistance=0.5);
scenario = struct("Frame","ENU","Depot_m",[-70 -70 h+12], ...
    "Pickup_m",[30 -30 h+12],"Destination_m",[-50 70 h+12], ...
    "CruiseUp_m",h+40,"Payload_kg",1.5,"Pickup_s",10,"Dropoff_s",15);
end
