function [runs,orders] = compareDispatchPolicies(seeds)
%COMPAREDISPATCHPOLICIES Replay matched Budapest shifts under both queue rules.
% Pass a seed or vector of distinct seeds for a shorter replay.
arguments
    seeds (1,:) double {mustBeNonempty,mustBeInteger,mustBeNonnegative,mustBeLessThan(seeds,4294967296)} = 42:141
end
if numel(unique(seeds))~=numel(seeds)
    error("UAV:Policy:Seed","Each seed must identify one independent pair.")
end
[s,sv] = budapestDeliveryScenario();
homes = [s.Depot_m;-10 -70 s.Depot_m(3);50 -70 s.Depot_m(3)];
outage = [850 1100 0];
hub = chargingHub("South",1:3,1,Outages_s=outage);
policies = ["urgent-first","deadline-first"];
results = cell(2,numel(seeds));
logs = cell(size(results));
for j = 1:numel(seeds)
    [base,sites] = budapestDeliveryRequests(s,Seed=seeds(j));
    % Add one order without changing any of the generator's random draws.
    extra = table("URG-001",1080,"P1","D3",0.5,"urgent",1260, ...
        VariableNames=base.Properties.VariableNames);
    requests = [base;extra];
    for k = 1:2
        % Allow the last deadline and return to pass before scoring energy.
        args = {'Duration_s',2500,'Policy',policies(k)};
        f = runDeliveryShift(s,sv,requests,sites,homes,args{:},Hubs=hub);
        if j==1
            % Compare each policy with itself before each new disturbance.
            clean = runDeliveryShift(s,sv,base,sites,homes,args{:},Hubs=chargingHub("South",1:3,1));
            interrupted = runDeliveryShift(s,sv,base,sites,homes,args{:},Hubs=hub);
            checkPast(clean,interrupted,outage(1))
            checkPast(interrupted,f,1080)
        end
        actual = f.Orders(:,requests.Properties.VariableNames);
        assert(isequal(sortrows(requests,"RequestID"),sortrows(actual,"RequestID")))
        assert(all(f.Charging.End_s<=outage(1) | f.Charging.Start_s>=outage(2)))
        [results{k,j},logs{k,j}] = scoreShift(f,seeds(j));
    end
    if mod(j,10)==0 || j==numel(seeds)
        fprintf("Verified %d of %d matched shifts per policy.\n",j,numel(seeds))
    end
end
runs = vertcat(results{:});
orders = vertcat(logs{:});
end

function checkPast(before,after,t)
% Compare attempts and full commitments, including returns still in flight.
assert(isequaln(before.Attempts(before.Attempts.Time_s<t,:),after.Attempts(after.Attempts.Time_s<t,:)))
assert(isequaln(before.Orders(before.Orders.Launch_s<t,:),after.Orders(after.Orders.Launch_s<t,:)))
assert(~any(after.Attempts.RequestID=="URG-001" & after.Attempts.Time_s<1080))
end

function [row,o] = scoreShift(f,seed)
o = f.Orders;
done = o.Status=="delivered";
assert(all(done | o.Status=="expired" | o.Status=="failed"))
assert(all(o.Landing_s(done)<=f.Duration_s))
injected = o.RequestID=="URG-001";
urgent = o.Priority=="urgent";
ordinary = ~urgent;
o.Response_s = o.Dropoff_s-o.Arrival_s;
o.Late_s = nan(height(o),1);
o.Late_s(done) = max(0,o.Dropoff_s(done)-o.Deadline_s(done));
o.Flight_Wh = nan(height(o),1);
e = f.Energy(f.Energy.State=="flight",:);
for i = find(done)'
    leg = e.UAV==o.UAV(i) & e.Start_s>=o.Launch_s(i) & e.End_s<=o.Landing_s(i);
    o.Flight_Wh(i) = sum(e.From_Wh(leg)-e.To_Wh(leg));
end
used = sum(e.From_Wh-e.To_Wh);
assert(abs(used-sum(o.Flight_Wh(done)))<1e-8)
breaches = nnz(done & o.ReturnCharge_Wh<f.Reserve_Wh-1e-9);
row = table(seed,f.Policy,nnz(done),nnz(~done),nnz(o.OnTime), ...
    done(injected),o.OnTime(injected),o.Wait_s(injected),o.Response_s(injected), ...
    nnz(urgent & ~done),mean(o.Response_s(urgent & done)), ...
    nnz(ordinary & ~done),mean(o.Late_s(ordinary & done)), ...
    used/nnz(done),breaches,f.Minimum_m,VariableNames=["Seed","Policy","Delivered", ...
    "Unserved","OnTime","InjectedDelivered","InjectedOnTime","InjectedWait_s", ...
    "InjectedResponse_s","UrgentUnserved","UrgentResponse_s","OrdinaryUnserved", ...
    "OrdinaryLateness_s","WhPerDelivery","ReserveBreaches","MinSeparation_m"]);
o = addvars(o,repmat(seed,height(o),1),repmat(f.Policy,height(o),1), ...
    Before=1,NewVariableNames=["Seed","Policy"]);
end
