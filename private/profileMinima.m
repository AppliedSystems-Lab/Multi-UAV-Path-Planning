function [minima,closest,pairs,knots] = profileMinima(profiles)
%PROFILEMINIMA Continuous separation without allocating playback frames.
count = numel(profiles);
% On the shared time intervals each vehicle has constant acceleration.
knots = unique(vertcat(profiles.Time));
[x,v,a] = arrayfun(@(p) statesAt(p,knots),profiles,UniformOutput=false);
pairs = nchoosek(1:count,2);
minima = zeros(size(pairs,1),1);
closest = zeros(size(minima));
for j = 1:size(pairs,1)
    first = pairs(j,1);
    second = pairs(j,2);
    [minima(j),closest(j)] = closestApproach(knots,x{first}-x{second}, ...
        v{first}-v{second},a{first}-a{second});
end
end
