function tests = testDeliveryRequests
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
s = struct("Frame","ENU","Pickup_m",[30 -30 10.5],"Destination_m",[-50 70 10.5]);
[r,sites] = budapestDeliveryRequests(s);
space = stateSpaceSE3();
space.StateBounds(1:3,:) = [-90 90;-90 90;0 40];
map = occupancyMap3D(1);
[x,y,z] = ndgrid(-6:6);
offset = [x(:) y(:) z(:)];
for k = 1:height(sites)
    setOccupancy(map,offset+sites.PositionENU_m(k,:),zeros(numel(x),1));
end
tc.TestData = struct("s",s,"r",r,"sites",sites, ...
    "sv",validatorOccupancyMap3D(space,Map=map,ValidationDistance=0.5));
end

function testFixedArrivalsAndClock(tc)
d = tc.TestData;
[release,bad] = deliveryRequestStream(flipud(d.r),d.sites,d.sv);
verifyEmpty(tc,bad);
first = release(0);
verifyEqual(tc,first.RequestID,"BUD-001");
verifyEqual(tc,first.Pickup_m,d.s.Pickup_m);
verifyEqual(tc,first.Destination_m,d.s.Destination_m);
verifyEmpty(tc,release(44.99));
pair = release(45);
verifyEqual(tc,pair.RequestID,["BUD-002";"BUD-003"]);
verifyEmpty(tc,release(45));
verifyError(tc,@() release(44),"UAV:Requests:Clock");
verifyEmpty(tc,release(74.99));
urgent = release(75);
verifyEqual(tc,urgent.Priority,"urgent");
verifyLessThan(tc,urgent.Deadline_s,min(pair.Deadline_s));
verifyEqual(tc,urgent.Deadline_s,255);
verifyEqual(tc,height(release(1000)),1);
verifyEmpty(tc,release(1001));
end

function testSeededWorkloadIsIndependent(tc)
s = tc.TestData.s;
state = rng;
first = budapestDeliveryRequests(s,Seed=42);
other = budapestDeliveryRequests(s,Seed=43);
again = budapestDeliveryRequests(s,Seed=42);
verifyEqual(tc,rng,state);
verifyEqual(tc,first,again);
verifyNotEqual(tc,first,other);
verifyEqual(tc,histcounts(first.Arrival_s,0:600:1800),[2 8 2]);
verifyEqual(tc,numel(unique(first.RequestID)),12);
verifyTrue(tc,issorted(first.Arrival_s));
verifyTrue(tc,all(first.Deadline_s>first.Arrival_s));
verifyTrue(tc,all(first.Payload_kg>0 & first.Payload_kg<=2));
end

function testSeparateReplaysAndFutureIsolation(tc)
d = tc.TestData;
r = budapestDeliveryRequests(d.s,Seed=42);
fast = deliveryRequestStream(r,d.sites,d.sv);
slow = deliveryRequestStream(r,d.sites,d.sv);
changed = r;
changed.Payload_kg(end) = 0.1;
alternate = deliveryRequestStream(changed,d.sites,d.sv);
seen = fast(0);
verifyEmpty(tc,seen);
for t = 60:60:1800
    batch = fast(t);
    verifyTrue(tc,all(batch.Arrival_s<=t & batch.Arrival_s>t-60));
    seen = [seen;batch]; %#ok<AGROW>
end
early = slow(1200);
verifyEqual(tc,early,alternate(1200));
verifyEqual(tc,[early;slow(1800)],seen);
verifyEqual(tc,seen(:,r.Properties.VariableNames),r);
end

function testRejectInvalidInputsAndKeepFirstID(tc)
d = tc.TestData;
r = d.r(ones(9,1),:);
r.RequestID = compose("R%d",(1:9)');
r.Arrival_s = (1:9)';
r.RequestID(2) = r.RequestID(1);
r.RequestID(3) = missing;
r.Deadline_s(4) = 4;
r.Payload_kg(5) = NaN;
r.Priority(6) = "unknown";
r.PickupID(7) = "missing";
r.DestinationID(8) = r.PickupID(8);
r.Arrival_s(9) = Inf;
[release,bad] = deliveryRequestStream(r,d.sites,d.sv);
verifyEqual(tc,bad.Reason,["duplicate request ID";"missing request ID";"invalid deadline"; ...
    "invalid payload";"invalid priority";"unknown or blocked pickup"; ...
    "pickup and destination coincide";"invalid arrival"]);
first = release(1);
verifyEqual(tc,first.RequestID,"R1");
verifyEmpty(tc,release(1000));
end

function testBlockedUnknownAndOutOfBoundsPads(tc)
d = tc.TestData;
sites = d.sites;
sites.PositionENU_m(3:5,:) = [120 0 10.5;0 10 10.5;NaN 0 10.5];
sv = validatorOccupancyMap3D(d.sv.StateSpace,Map=copy(d.sv.Map),ValidationDistance=0.5);
% A voxel near the pad blocks the 4 m margin even with a clear centre.
setOccupancy(sv.Map,d.s.Pickup_m+[2 0 0],1);
[release,bad] = deliveryRequestStream(d.r,sites,sv);
verifyEqual(tc,height(bad),height(d.r));
verifyEqual(tc,bad.Reason(1:2),["unknown or blocked pickup";"unknown or blocked destination"]);
verifyEmpty(tc,release(1000));
end

function testAmbiguousSiteAndFrame(tc)
d = tc.TestData;
d.sites.SiteID(2) = d.sites.SiteID(1);
verifyError(tc,@() deliveryRequestStream(d.r,d.sites,d.sv),"UAV:Requests:Sites");
d.s.Frame = "NED";
verifyError(tc,@() budapestDeliveryRequests(d.s),"UAV:Requests:Frame");
end
