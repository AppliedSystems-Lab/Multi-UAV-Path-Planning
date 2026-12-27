function tests = testAlertResponse
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
% The last leg runs from t=7 to 19. At t=10 the drone is at x=8,
% travelling at 4 m/s. Maximum braking stops it at x=12 at t=12.
routes = {[-20 0 0.5;0 0 0.5;40 0 0.5],[-5 35 0.5;5 35 0.5]};
tc.TestData.flight = evaluateConstrainedSchedule(routes,[0 0],4,2,60);
tc.TestData.sv = makeValidator(40);
end

function testBrakeAndResume(tc)
d = tc.TestData;
r = report(9.5,[24 -5 0.5],[0 1 0]);
plan = react(d.flight,r,d.sv);
verifyEqual(tc,plan.Action,"brake");
verifyEqual(tc,plan.Command_s,10);
verifyEqual(tc,plan.Stop_s,12);
verifyEqual(tc,plan.Flight.Profiles(2),d.flight.Profiles(2));
p = plan.Flight.Profiles(1);
verifyEqual(tc,p.Position(p.Time==10,:),[8 0 0.5],AbsTol=1e-10);
verifyEqual(tc,p.Velocity(p.Time==10,:),[4 0 0],AbsTol=1e-10);
verifyEqual(tc,p.Position(p.Time==12,:),[12 0 0.5],AbsTol=1e-10);
verifyGreaterThan(tc,p.WaypointDeparture(end-1),12);
verifyMotion(tc,d.flight,plan);
verifyGreaterThanOrEqual(tc,plan.PredictedMin_m,2.5);
verifyLessThan(tc,plan.Planning_s,plan.Budget_s);
end

function testStationaryBlockRequiresDiversion(tc)
d = tc.TestData;
r = report(9.5,[24 0 0.5],[0 0 0]);
plan = react(d.flight,r,d.sv);
verifyEqual(tc,plan.Action,"divert");
verifyMotion(tc,d.flight,plan);
p = plan.Flight.Profiles(1);
verifyGreaterThan(tc,max(abs(p.Position(:,2))),10);
verifyGreaterThan(tc,p.WaypointDeparture(3),plan.Stop_s);
blocked = react(d.flight,r,makeValidator(3));
verifyFalse(tc,blocked.Resolved);
verifyTrue(tc,contains(blocked.Reason,"map") && contains(blocked.Reason,"obstacle"));
verifyEqual(tc,blocked.Flight,d.flight);
end

function testAlertWhileAlreadyBraking(tc)
d = tc.TestData;
r = report(17.1,[40 0 0.5],[0 0 0]);
plan = react(d.flight,r,d.sv);
verifyFalse(tc,plan.Resolved);
verifyEqual(tc,plan.Reason,"already braking to destination");
verifyEqual(tc,plan.Stop_s,19,AbsTol=1e-10);
verifyEqual(tc,plan.Flight,d.flight);
end

function testNoTimeOrNoWarning(tc)
d = tc.TestData;
late = react(d.flight,report(10,[8 0 0.5],[0 0 0]),d.sv);
verifyFalse(tc,late.Resolved);
verifyEqual(tc,late.Reason,"insufficient warning");
clearPlan = react(d.flight,report(10,[8 20 0.5],[0 0 0]),d.sv);
verifyEqual(tc,clearPlan.Action,"unchanged");
verifyEqual(tc,clearPlan.Flight,d.flight);
verifyTrue(tc,clearPlan.Resolved);
end

function testNoFutureKnowledge(tc)
d = tc.TestData;
r = report(9.5,[24 0 0.5],[0 0 0]);
a = react(d.flight,r,d.sv);
b = react(d.flight,[r;report(9.8,[100 0 0.5],[20 0 0])],d.sv);
verifyEqual(tc,b.Flight,a.Flight);
verifyEqual(tc,b.PredictedMin_m,a.PredictedMin_m);
end

function testStationaryTurnAndExpiredDeadline(tc)
d = tc.TestData;
routes = {[0 -20 0.5;0 0 0.5;40 0 0.5],[-5 35 0.5;5 35 0.5]};
flight = evaluateConstrainedSchedule(routes,[0 0],4,2,60);
r = report(7.2,[24 0 0.5],[0 0 0]);
plan = react(flight,r,d.sv);
verifyEqual(tc,plan.Action,"divert");
verifyGreaterThan(tc,plan.Flight.Profiles(1).WaypointDeparture(2),8.5);
verifyMotion(tc,flight,plan);
events = monitorFinalLeg(flight,1,r,6,2,0.5);
missed = respondToAlert(flight,1,r,events,d.sv,2,0.5,CommandDelay=eps);
verifyFalse(tc,missed.Resolved);
verifyEqual(tc,missed.Reason,"deadline missed");
verifyEqual(tc,missed.Flight,flight);
end

function testPeerAtStopRejectsManeuver(tc)
routes = {[-20 0 0.5;0 0 0.5;40 0 0.5],[12 -40 0.5;12 0 0.5]};
f = evaluateConstrainedSchedule(routes,[0 0],4,2,60);
plan = react(f,report(9.5,[24 0 0.5],[0 0 0]),tc.TestData.sv);
verifyFalse(tc,plan.Resolved);
verifyTrue(tc,contains(plan.Reason,"peer"));
end

function verifyMotion(tc,original,plan)
p = plan.Flight.Profiles(1);
old = original.Profiles(1);
before = old.Time<plan.Command_s;
verifyEqual(tc,p.Time(p.Time<plan.Command_s),old.Time(before));
for field = ["Position","Velocity","Acceleration"]
    verifyEqual(tc,p.(field)(p.Time<plan.Command_s,:),old.(field)(before,:));
end
dt = diff(p.Time);
verifyGreaterThan(tc,min(dt),0);
verifyEqual(tc,diff(p.Velocity),dt.*p.Acceleration(1:end-1,:),AbsTol=1e-9);
verifyEqual(tc,diff(p.Position),dt.*(p.Velocity(1:end-1,:)+p.Velocity(2:end,:))/2,AbsTol=1e-9);
verifyLessThanOrEqual(tc,max(vecnorm(p.Acceleration,2,2)),original.Acceleration+1e-9);
verifyLessThanOrEqual(tc,max(vecnorm(p.Velocity,2,2)),p.SpeedCap+1e-9);
verifyEqual(tc,p.Position(end,:),old.Position(end,:));
verifyEqual(tc,p.Velocity(end,:),[0 0 0]);
% Check turn time between every pair of consecutive moving segments.
segments = find(vecnorm(diff(p.Position),2,2)>1e-10);
for j = 2:numel(segments)
    a = segments(j-1);
    b = segments(j);
    u = p.Position(a+1,:)-p.Position(a,:);
    w = p.Position(b+1,:)-p.Position(b,:);
    angle = atan2d(norm(cross(u,w)),dot(u,w));
    verifyLessThanOrEqual(tc,angle,original.TurnRate*(p.Time(b)-p.Time(a+1))+1e-8);
end
end

function plan = react(flight,r,sv)
events = monitorFinalLeg(flight,1,r,6,2,0.5);
plan = respondToAlert(flight,1,r,events,sv,2,0.5);
end

function r = report(received,position,velocity)
r = table(received-0.5,received,position,velocity, ...
    VariableNames=["Sample_s","Received_s","Position_m","Velocity_mps"]);
end

function sv = makeValidator(width)
space = stateSpaceSE3();
space.StateBounds(1:3,:) = repmat([-60 60],3,1);
map = occupancyMap3D(1);
[x,y,z] = ndgrid(-50:50,-width:width,-2:2);
setOccupancy(map,[x(:) y(:) z(:)]+0.5,zeros(numel(x),1));
sv = validatorOccupancyMap3D(space,Map=map,ValidationDistance=0.5);
end
