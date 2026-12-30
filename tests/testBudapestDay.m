function tests = testBudapestDay
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
% Synthetic 30 s bookings, with a shared approach for all routes. A
% second launch must wait two ticks. All five hubs use separate chargers.
net.Hubs = zeros(5,3);
net.Step = 10;
net.Margin = 18;
net.Turnaround = 30;
net.Power = 600;
net.Battery = deliveryBattery();
net.Reserve = 24;
net.Empty = 20*ones(15,1);
net.PerKg = ones(15,1);
net.Finish = 30*ones(15,1);
net.Drop = 20*ones(15,1);
net.MapClear = true(15,1);
net.Gap = repmat(reshape([0 9 18 27],1,1,4),15,15);
net.When = repmat(reshape(0:10:30,1,1,4),15,15);
tc.TestData.net = net;
end

function testWorkload(tc)
before = rng;
o = budapestDayOrders(24001);
verifyEqual(tc,o,budapestDayOrders(24001))
verifyNotEqual(tc,o,budapestDayOrders(24002))
verifyEqual(tc,rng,before)
verifyEqual(tc,height(o),2000)
verifyEqual(tc,nnz(o.Urgent),100)
verifyTrue(tc,issorted(o.Arrival_s) && all(o.Arrival_s>=0 & o.Arrival_s<86400))
verifyEqual(tc,o.Deadline_s-o.Arrival_s,480-300*o.Urgent)
verifyTrue(tc,all(o.Route>=1 & o.Route<=15 & o.Hub==ceil(o.Route/3)))
end

function testSlotBoundariesAndOrderLedger(tc)
net = tc.TestData.net;
[s,o] = runBudapestDay(net,27,Requests=300,Duration_s=1200,PortsPerHub=1);
booked = isfinite(o.Launch_s);
verifyTrue(tc,all(diff(sort(o.Launch_s(booked)))>=20))
verifyEqual(tc,s.Minimum_m,18)
verifyGreaterThan(tc,s.SeparationRejections,0)
verifyGreaterThan(tc,s.Queued,0)
verifyGreaterThan(tc,s.Expired,0)
verifyEqual(tc,s.Delivered+s.Unserved,300)
verifyEqual(tc,s.Unserved,s.Pending+s.Active+s.Expired+s.Rejected)
verifyEqual(tc,s.Delivered,nnz(o.Dropoff_s<=s.Duration_s))
verifyTrue(tc,all(o.Deadline_s(o.Status=="expired")<=s.Duration_s))
verifyTrue(tc,all(o.Launch_s(booked)>=o.Arrival_s(booked) & o.Launch_s(booked)<o.Deadline_s(booked)))
verifyEqual(tc,o.Energy_Wh(booked),20+o.Payload_kg(booked))
verifyEqual(tc,(o.Charged_s(booked)-o.Plug_s(booked))*600/3600,o.Energy_Wh(booked),AbsTol=1e-9)
verifyTrue(tc,all(o.Queue_s(booked)>=0))
verifyEqual(tc,o.Hub(booked),o.Port(booked))
end

function testNoDoubleBooking(tc)
net = tc.TestData.net;
[~,o] = runBudapestDay(net,42,Requests=250,Duration_s=3000,AircraftPerHub=1,PortsPerHub=1);
for h = 1:5
    jobs = sortrows(o(o.UAV==h,:),"Launch_s");
    verifyGreaterThan(tc,height(jobs),1)
    verifyTrue(tc,all(jobs.Launch_s(2:end)>=jobs.Charged_s(1:end-1)))
end
end

function testRejectAndCutoff(tc)
net = tc.TestData.net;
net.Reserve = 110;
[r,o] = runBudapestDay(net,9,Requests=20,Duration_s=1000);
verifyEqual(tc,r.Rejected,20)
verifyTrue(tc,all(o.Status=="rejected" & o.Energy_Wh==0))
verifyEqual(tc,r.Minimum_m,Inf)
net.Reserve = 24;
[r,o] = runBudapestDay(net,9,Requests=20,Duration_s=1);
verifyEqual(tc,r.Active,1)
verifyEqual(tc,r.Pending,19)
verifyTrue(tc,o.Urgent(o.Status=="active"))
verifyEqual(tc,r.Delivered,0)
net.MapClear(1) = false;
verifyError(tc,@() runBudapestDay(net,42),"UAV:Day:Network")
end
