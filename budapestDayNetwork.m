function networks = budapestDayNetwork(layouts)
%BUDAPESTDAYNETWORK Validate reusable hub-to-pad round trips on both tiles.
% Build several layouts against the same survey, keeping pad IDs and heights.
arguments
    layouts (1,:) string {mustBeNonempty,mustBeMember(layouts,["Reference","Central","Offset"])} = "Reference"
end
config = logisticsCity("Budapest");
original = config.Hubs;
for k = 1:numel(layouts)
    config.Hubs(:,:,k) = original;
    switch layouts(k)
        case "Central"
            config.Hubs(:,1:2,k) = [0 0;20 40;180 0;220 -20;380 0];
        case "Offset"
            config.Hubs(:,1:2,k) = [-20 20;40 20;140 20;260 -20;340 20];
    end
end
networks = cityDayNetwork(config);
end
