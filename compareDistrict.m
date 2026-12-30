function [daily,net,map] = compareDistrict(seeds)
%COMPAREDISTRICT Replay paired 10,000-order days with one or two ports per hub.
% [daily,net,map] = compareDistrict(24001:24003) runs three pairs in memory.
arguments
    seeds (1,:) double {mustBeInteger,mustBeNonnegative,mustBeNonempty} = 24001:24100
end
assert(numel(unique(seeds))==numel(seeds),"Supply distinct trial seeds.")
[net,map] = districtNetwork();
rows = cell(2,numel(seeds));
for k = 1:numel(seeds)
    for ports = 1:2
        [day,orders] = runBudapestDay(net,seeds(k),Requests=10000, ...
            AircraftPerHub=5,PortsPerHub=ports);
        if ports==1
            demand = orders(:,1:7);
        else
            assert(isequal(demand,orders(:,1:7)),"Workloads differ within a pair.")
        end
        assert(day.MapViolations+day.ReserveFailures+day.SeparationViolations==0)
        rows{ports,k} = removevars(day,"Runtime_s");
    end
    if mod(k,10)==0
        fprintf("Finished %d of %d paired days.\n",k,numel(seeds))
    end
end
daily = vertcat(rows{:});
if isequal(seeds,24001:24100)
    root = fileparts(mfilename("fullpath"));
    writetable(daily,fullfile(root,"Results","District_days.csv"))
end
end
