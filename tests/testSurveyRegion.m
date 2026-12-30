function tests = testSurveyRegion
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
end

function testOriginalFlight(tc)
r = surveyRegion();
verifyEqual(tc,r.Bounds_m,[-150 150;-150 150])
verifyEqual(tc,r.Path_m,[-120 -120;120 -120;120 -60;-120 -60;-120 0; ...
    120 0;120 60;-120 60;-120 120;120 120])
verifyEqual(tc,r.Times_s,0:15:135)
verifyEqual(tc,r.SurveyHeight_m,70)
end

function testSharedFrame(tc)
r = surveyRegion(EastEdges_m=[-150 150 450]);
verifyEqual(tc,r.Bounds_m,[-150 450;-150 150])
verifyEqual(tc,unique(r.Path_m(:,1)),[-120;420])
verifyEqual(tc,r.Times_s(2),540/16)
verifyEqual(tc,r.Origin,surveyRegion().Origin)
xyz = [149 -20 40;150 -20 40;151 -20 40];
lla = enu2lla(xyz,r.Origin,"ellipsoid");
verifyEqual(tc,lla2enu(lla,r.Origin,"ellipsoid"),xyz,AbsTol=1e-5)
verifyGreaterThan(tc,min(diff(lla(:,2))),0)
end

function testMatchedCityInputs(tc)
b = logisticsCity("Budapest");
p = logisticsCity("Pecs");
verifyEqual(tc,b.Region,surveyRegion(EastEdges_m=[-150 150 450]))
verifyEqual(tc,p.Region.Origin,[46.0725 18.2110 0])
verifyEqual(tc,p.Region.Bounds_m,b.Region.Bounds_m)
verifyEqual(tc,p.Region.Path_m,b.Region.Path_m)
verifyNotEqual(tc,p.Region.Buildings,b.Region.Buildings)
verifyNotEqual(tc,p.BuildingSHA256,b.BuildingSHA256)
verifyEqual(tc,p.Destination,b.Destination)
verifyEqual(tc,p.Hubs(:,3),b.Hubs(:,3))
verifyEqual(tc,p.Pads(:,3),b.Pads(:,3))
verifyNotEqual(tc,p.Hubs(:,1:2),b.Hubs(:,1:2))
for c = [b p]
    verifyEqual(tc,c.Version,1)
    xyz = [c.Hubs;c.Pads]+[0 0 c.OriginGround_m];
    bounds = c.Region.Bounds_m;
    verifyTrue(tc,all(xyz(:,1:2)-4>=bounds(:,1)' & xyz(:,1:2)+4<=bounds(:,2)','all'))
    lla = enu2lla(xyz,c.Region.Origin,"ellipsoid");
    verifyEqual(tc,lla2enu(lla,c.Region.Origin,"ellipsoid"),xyz,AbsTol=1e-5)
end
end

function testRejectWrongCityInputs(tc)
b = logisticsCity("Budapest");
p = logisticsCity("Pecs");
verifyError(tc,@() citySurvey(p.Region,ExpectedSHA256=b.BuildingSHA256),"UAV:Survey:Source")
p.Region.Buildings = b.Region.Buildings;
verifyError(tc,@() citySurvey(p.Region),"UAV:Survey:Extent")
end

function testSiteClearanceAtBoundary(tc)
c = logisticsCity("Pecs");
c.Pads(1,1) = c.Region.Bounds_m(1,2)-3;
verifyError(tc,@() cityDayNetwork(c),"UAV:City:Bounds")
c = logisticsCity("Budapest");
c.Hubs(:,:,2) = c.Hubs;
c.Hubs(1,2,2) = c.Region.Bounds_m(2,1)+3;
verifyError(tc,@() cityDayNetwork(c),"UAV:City:Bounds")
end

function testNewCityAssignments(tc)
c = logisticsCity("Pecs");
for invalid = [1 9]
    d = c.Destination;
    d(1,2) = invalid;
    verifyError(tc,@() configureCity("Example",c.Region,c.Hubs,c.Pads,d),"UAV:City:Destinations")
end
end

function testNewCityFlightBounds(tc)
c = logisticsCity("Budapest");
args = {"Example",c.Region,c.Hubs,c.Pads,c.Destination};
verifyError(tc,@() configureCity(args{:},Cruise_m=30),"UAV:City:Cruise")
verifyError(tc,@() configureCity(args{:},Cruise_m=77),"UAV:City:Cruise")
args{3}(1,3) = 8;
verifyError(tc,@() configureCity(args{:}),"UAV:City:Bounds")
end

function testGeographicBoundsAndTracks(tc)
origin = [47.5 19 0];
g = [47.499 47.501 18.998 19.002];
r = surveyRegion(Origin=origin,GeoBounds=g,PassSpacing_m=40,Inset_m=15, ...
    SurveyHeight_m=80,Terrain="test",Buildings="district.osm");
verifyLessThanOrEqual(tc,r.Coverage_deg([1 3]),g([1 3])+1e-8)
verifyGreaterThanOrEqual(tc,r.Coverage_deg([2 4]),g([2 4])-1e-8)
verifyLessThanOrEqual(tc,max(diff(unique(r.Path_m(:,2)))),40+1e-8)
verifyEqual(tc,r.Terrain,"test")
verifyEqual(tc,r.Buildings,"district.osm")
verifyGreaterThan(tc,min(diff(r.Times_s)),0)
end

function testInvalidBoundsAndSources(tc)
verifyError(tc,@() surveyRegion(EastEdges_m=[-150 150 100]),"UAV:Survey:Bounds")
verifyError(tc,@() surveyRegion(NorthEdges_m=[-5 5]),"UAV:Survey:Bounds")
verifyError(tc,@() surveyRegion(Origin=[91 19 0]),"UAV:Survey:Origin")
verifyError(tc,@() surveyRegion(GeoBounds=[47 48 18 20],EastEdges_m=[-150 150]),"UAV:Survey:Bounds")
r = surveyRegion(Origin=[46 19 0]);
verifyError(tc,@() budapestSurvey(Region=r),"UAV:Survey:Extent")
verifyError(tc,@() budapestSurvey(Region=r,CrossPasses=true),"UAV:Survey:Passes")
end

function testUnknownAndInflatedSeam(tc)
% Free endpoints on either side cannot justify flying through an unknown
% seam. An obstacle just east of the seam must inflate westward as well.
map = occupancyMap3D(1);
space = stateSpaceSE3();
space.StateBounds(1:3,:) = [130 170;-10 10;0 20];
sv = validatorOccupancyMap3D(space,Map=map,ValidationDistance=0.5);
[x,y,z] = ndgrid(135:164,-4:4,6:14);
xyz = [x(:) y(:) z(:)]+0.5;
known = xyz(:,1)~=150.5;
setOccupancy(map,xyz(known,:),zeros(nnz(known),1));
route = [140 0 10;160 0 10];
verifyError(tc,@() trackingAwareRoute(route,sv,1,0),"UAV:Tracking:NoRoute")
setOccupancy(map,xyz(~known,:),zeros(nnz(~known),1));
verifyEqual(tc,trackingAwareRoute(route,sv,1,0),route)
setOccupancy(map,[150.5 0.5 10.5],1);
verifyEqual(tc,checkOccupancy(map,[149.5 0.5 10.5]),0)
inflate(map,3)
% Inflation on previously free cells can yield 0.5 occupancy (unknown).
% Neither unknown nor occupied is traversable.
verifyNotEqual(tc,checkOccupancy(map,[149.5 0.5 10.5]),0)
verifyEqual(tc,checkOccupancy(map,[146.5 0.5 10.5]),0)
verifyError(tc,@() trackingAwareRoute(route,sv,1,0),"UAV:Tracking:NoRoute")
end

function testMergeRetainsInflationFromEitherSide(tc)
a = occupancyMap3D(1);
b = occupancyMap3D(1);
points = [(145.5:149.5)' repmat([0.5 10.5],5,1)];
setOccupancy(a,points,zeros(5,1))
% The obstacle is just beyond the merge box. The two nearest free
% observations cannot erase the buffer in either merge order.
setOccupancy(b,[150.5 0.5 10.5],1)
box = [145 150;0 1;10 11];
[first,c] = combineSurveyMaps(a,b,box,Guard_m=2);
second = combineSurveyMaps(b,a,box,Guard_m=2);
verifyEqual(tc,checkOccupancy(first,points),[0;0;0;-1;-1])
verifyEqual(tc,checkOccupancy(second,points),checkOccupancy(first,points))
verifyEqual(tc,c.UnknownAfter,2)
verifyEqual(tc,checkOccupancy(a,points),zeros(5,1))
end
