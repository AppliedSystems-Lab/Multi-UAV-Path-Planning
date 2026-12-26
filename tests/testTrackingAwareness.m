function tests = testTrackingAwareness
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
tc.TestData.route = [-5.5 0.5 0.5; 0.5 0.5 0.5; 6.5 0.5 0.5];
end

function testIndependentSurveysPreserveObstacles(tc)
base = occupancyMap3D(1);
extra = occupancyMap3D(1);
xyz = [(0.5:5.5)' repmat([0.5 0.5],6,1)];
setOccupancy(base,xyz(1:3,:),[1;0;0]);
setOccupancy(extra,xyz([1 2 4 5],:),[0;1;0;1]);
[map,c] = combineSurveyMaps(base,extra,[0 6; 0 1; 0 1]);
verifyEqual(tc,checkOccupancy(map,xyz),[1;1;0;0;1;-1]);
verifyEqual(tc,checkOccupancy(base,xyz),[1;0;0;-1;-1;-1]);
verifyEqual(tc,[c.UnknownBefore c.UnknownAfter c.FreeToOccupied],[3 1 1]);
verifyError(tc,@() combineSurveyMaps(base,occupancyMap3D(2),[0 6;0 1;0 1]),"UAV:Survey:Grid");
end

function testUnknownBesideLegForcesDetour(tc)
route = tc.TestData.route;
sv = sampleValidator();
verifyEqual(tc,checkOccupancy(sv.Map,[0.5 1.5 0.5]),-1);
verifyEqual(tc,trackingAwareRoute(route,sv,0,2),route);
revised = trackingAwareRoute(route,sv,1,2);
verifyEqual(tc,revised([1 end],:),route([1 end],:));
verifyEqual(tc,revised(2,:),[0.5 -0.5 0.5]);
verifyEqual(tc,trackingAwareRoute(revised,sv,1,0),revised);
end

function testOccupiedAndInfeasibleCorridors(tc)
route = tc.TestData.route;
sv = sampleValidator();
setOccupancy(sv.Map,[0.5 1.5 0.5],1);
verifyError(tc,@() trackingAwareRoute(route,sv,1,0),"UAV:Tracking:NoRoute");
verifyEqual(tc,trackingAwareRoute(route,sv,1,2),[route(1,:);0.5 -0.5 0.5;route(end,:)]);
setOccupancy(sv.Map,route(1,:),1);
verifyError(tc,@() trackingAwareRoute(route,sv,1,2),"UAV:Tracking:NoRoute");
end

function testNoEditsOnClearRoute(tc)
route = tc.TestData.route;
sv = sampleValidator();
setOccupancy(sv.Map,[0.5 1.5 0.5],0);
verifyEqual(tc,trackingAwareRoute(route,sv,1,2),route);
verifyError(tc,@() trackingAwareRoute(route([1 1 3],:),sv),"UAV:Tracking:Route");
end

function testMatchedNoiseWhenRouteDurationChanges(tc)
routes = {[0 0 0; 20 0 0],[0 10 0; 3 10 0],[0 20 0; 4 20 0]};
f = evaluateConstrainedSchedule(routes,[0 1 2],6,2,60);
ref = evaluateWindTrial(f,10055);
for length = [10 30]
    routes{1}(2,1) = length;
    g = evaluateConstrainedSchedule(routes,f.Delays,6,2,60);
    new = evaluateWindTrial(g,10055,ReferenceDurations=max(f.ArrivalTimes)-f.Delays);
    n = min(numel(ref.Time),numel(new.Time))-1;
    for k = 1:3
        for label = ["Wind","Tracking","Combined"]
            original = ref.(label).Positions{k}-ref.Reference{k};
            updated = new.(label).Positions{k}-new.Reference{k};
            verifyEqual(tc,original(1:n,:),updated(1:n,:),"AbsTol",1e-12);
        end
    end
end
end

function sv = sampleValidator()
space = stateSpaceSE3();
space.StateBounds(1:3,:) = repmat([-12 12],3,1);
map = occupancyMap3D(1);
[x,y,z] = ndgrid(-10:10,-5:5,-5:5);
points = [x(:) y(:) z(:)]+0.5;
points(all(points==[0.5 1.5 0.5],2),:) = [];
setOccupancy(map,points,zeros(size(points,1),1));
sv = validatorOccupancyMap3D(space,Map=map,ValidationDistance=0.5);
end
