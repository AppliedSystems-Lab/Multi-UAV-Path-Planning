function tests = testScheduleFleet
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
end

function jobs = crossing()
routes = {[-10 0 0;10 0 0];[0 -10 0;0 10 0];[0 0 -10;0 0 10]};
jobs = table([11;32;75],routes,zeros(3,1),repmat(6,3,1),repmat(2,3,1),[1;2;1], ...
    VariableNames=["UAV","Route_m","Earliest_s","Latest_s","Speed_mps","Priority"]);
end

function testPriorityAndContinuousCrossing(tc)
% Each route crosses at 5.5 seconds, between cruise knots.
jobs = crossing();
p = scheduleFleet(jobs,1);
verifyEqual(tc,p,scheduleFleet(flipud(jobs),1));
verifyEqual(tc,p.Schedule.Launch_s,[1;0;2]);
verifyEqual(tc,p.Schedule.ConflictRejections,[1;0;2]);
verifyEqual(tc,p.Minimum_m,sqrt(2),AbsTol=1e-10);
checkAllPairs(tc,p)
end

function testMotionLimitsAndWindow(tc)
jobs = crossing();
jobs.Speed_mps = [1;2;3];
jobs.Earliest_s = [0;2.5;3];
jobs.Latest_s = jobs.Earliest_s;
p = scheduleFleet(jobs,0.2);
verifyEqual(tc,p.Schedule.Launch_s,jobs.Earliest_s)
for k = 1:3
    verifyEqual(tc,max(vecnorm(p.Profiles(k).Velocity,2,2)),jobs.Speed_mps(k),AbsTol=1e-10)
end
checkAllPairs(tc,p)
end

function testSingleAndExpired(tc)
jobs = crossing();
p = scheduleFleet(jobs(1,:),1);
verifyEqual(tc,p.Schedule.Finish_s,11)
verifyEmpty(tc,p.Separation)
verifyEqual(tc,p.Minimum_m,Inf)
p = scheduleFleet(jobs(1,:),1,Now_s=7);
verifyEqual(tc,p.Schedule.Reason,"window expired")
verifyTrue(tc,isnan(p.Schedule.Launch_s))
end

function testReplanAroundHold(tc)
jobs = crossing();
jobs.Route_m{2} = [0 -10 0;0 0 0;0 10 0];
jobs.Holds = {[];[2 5];[]};
jobs.Earliest_s([1 3]) = 2;
jobs.Latest_s([1 3]) = 12;
before = scheduleFleet(jobs,1);
verifyGreaterThan(tc,before.Schedule.Launch_s(1),5)
checkAllPairs(tc,before)
% One new route avoids the crossing. The other window now closes mid-hold.
jobs.Route_m{3} = [0 0 -10;10 0 -10];
jobs.Latest_s(1) = 4;
after = scheduleFleet(flipud(jobs),1,Previous=before,Now_s=1);
verifyEqual(tc,after.Profiles(2),before.Profiles(2))
verifyTrue(tc,isnan(after.Schedule.Launch_s(1)))
verifyEqual(tc,after.Schedule.Reason,["separation";"";""])
verifyEqual(tc,after.Schedule.Launch_s(3),2)
checkAllPairs(tc,after)
jobs.Speed_mps(2) = 3;
verifyError(tc,@() scheduleFleet(jobs,1,Previous=before,Now_s=1),"UAV:Fleet:Replan")
end

function testInFlightRevisionAndRollback(tc)
jobs = crossing();
jobs = jobs(1:2,:);
jobs.Route_m = {[-10 0 0;0 0 0;10 0 0];[0 -16 0;0 16 0]};
jobs.Latest_s(:) = 0;
base = scheduleFleet(jobs,1);
verifyEqual(tc,base.Schedule.Launch_s,[0;0])
% UAV 11 stops at 6 s. UAV 32 crosses its stop at 8.5 s.
jobs.Holds = {[2 4];[]};
blocked = scheduleFleet(jobs,1,Previous=base,Now_s=2);
verifyEqual(tc,blocked.Profiles,base.Profiles)
verifyEqual(tc,blocked.Jobs,base.Jobs)
verifyEqual(tc,blocked.Schedule.ConflictRejections,[1;0])
verifyNotEmpty(tc,char(blocked.Schedule.Reason(1)))
jobs.Holds{1} = [2 0.5];
safe = scheduleFleet(jobs,1,Previous=blocked,Now_s=3);
verifyEqual(tc,safe.Schedule.Finish_s,base.Schedule.Finish_s+[0.5;0])
checkAllPairs(tc,safe)
jobs.Route_m{1}(2,2) = 1;
verifyError(tc,@() scheduleFleet(jobs,1,Previous=safe,Now_s=4),"UAV:Fleet:Replan")
end

function testParkedAircraftAndArrival(tc)
jobs = crossing();
jobs = jobs(1:2,:);
jobs.Route_m{2} = [0 -10 0;0 0 0];
jobs.Earliest_s(1) = 5;
p = scheduleFleet(jobs,1);
verifyEqual(tc,p.Schedule.Reason(1),"separation")
checkAllPairs(tc,p)
% The priority flight would intersect the waiting aircraft's start pad.
jobs.Route_m{2} = [0 -10 0;-10 0 0];
p = scheduleFleet(jobs,1);
verifyEqual(tc,p.Schedule.Reason(2),"separation")
checkAllPairs(tc,p)
end

function testTenAircraft(tc)
jobs = crossing();
jobs = jobs(ones(10,1),:);
jobs.UAV = (101:110)';
for k = 1:10
    jobs.Route_m{k}(:,3) = 5*k;
end
p = scheduleFleet(jobs,5);
verifyEqual(tc,p.Minimum_m,5)
verifyEqual(tc,height(p.Separation),45)
verifyEqual(tc,p.Schedule.Launch_s,zeros(10,1))
end

function testRejectInvalidInputs(tc)
jobs = crossing();
verifyError(tc,@() scheduleFleet(jobs([1 1],:),1),"UAV:Fleet:IDs")
jobs.Latest_s(1) = -1;
verifyError(tc,@() scheduleFleet(jobs,1),"UAV:Fleet:Limits")
jobs = crossing();
jobs.Route_m{2} = jobs.Route_m{1};
verifyError(tc,@() scheduleFleet(jobs,1),"UAV:Fleet:Conflict")
end

function checkAllPairs(tc,plan)
% Independent replay on a 1 ms grid. Integrate each acceleration phase
% directly and enumerate all pairs without using the planner's knot search.
dt = 0.001;
stop = max(arrayfun(@(p) p.Time(end),plan.Profiles));
time = [(0:dt:stop)';stop];
n = height(plan.Jobs);
xyz = zeros(numel(time),3,n);
for k = 1:n
    p = plan.Profiles(k);
    x = p.Position(1,:);
    v = [0 0 0];
    for j = 1:numel(p.Time)
        a = p.Acceleration(j,:);
        ix = time>=p.Time(j);
        if j<numel(p.Time)
            ix = ix & time<p.Time(j+1);
        end
        t = time(ix)-p.Time(j);
        xyz(ix,:,k) = x+t.*v+0.5*t.^2.*a;
        if j<numel(p.Time)
            duration = p.Time(j+1)-p.Time(j);
            x = x+duration*v+0.5*duration^2*a;
            v = v+duration*a;
        end
    end
end
for i = 1:n
    for j = i+1:n
        d = min(vecnorm(xyz(:,:,i)-xyz(:,:,j),2,2));
        pair = plan.Separation.UAV1==plan.Jobs.UAV(i) & plan.Separation.UAV2==plan.Jobs.UAV(j);
        exact = plan.Separation.Minimum_m(pair);
        % A nearest grid point is at most half a time step from the minimum.
        bound = sum(plan.Jobs.Speed_mps([i j]))*dt/2;
        verifyGreaterThanOrEqual(tc,d-bound,plan.Required_m)
        verifyGreaterThanOrEqual(tc,d-exact,-1e-9)
        verifyLessThanOrEqual(tc,d-exact,bound+1e-9)
    end
end
end
