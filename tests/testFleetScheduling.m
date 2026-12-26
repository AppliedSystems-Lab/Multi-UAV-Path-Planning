function tests = testFleetScheduling
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
end

function testPairFixIntroducesAnotherConflict(tc)
% UAVs 1 and 2 meet at t=3. Delaying 2 moves its next crossing onto UAV 3.
routes = {[-3 0 0; 3 0 0],[0 -3 0; 0 3 0],[-5 1 0; 2 1 0]};
pair = resolveCrossingDelay(routes{1},routes{2},1,0.6);
wrong = evaluateFlightSchedule(routes,[0 pair.After.Delay 0],1,0.6);
verifyEqual(tc,wrong.Pairs,[1 2; 1 3; 2 3]);
verifyGreaterThan(tc,wrong.PairMinimum(1),0.6);
verifyEqual(tc,wrong.PairMinimum(3),0,"AbsTol",1e-12);
verifyEqual(tc,wrong.PairClosestTime(3),5,"AbsTol",1e-12);
fleet = scheduleThreeUAVs(routes,1,0.6);
verifyEqual(tc,fleet.After.Delays,[1 0 0]);
verifyGreaterThanOrEqual(tc,fleet.After.PairMinimum,0.6);
verifyEqual(tc,fleet.After.ConflictDuration,zeros(3,1));
verifyEqual(tc,fleet.After.ArrivalTimes,[7 6 7]);
end

function testThreeWayEncounterAndDelayBudget(tc)
% Perpendicular legs cross at the origin. Every pair needs distinct times.
routes = {[-4 0 0; 4 0 0],[0 -4 0; 0 4 0],[0 0 -4; 0 0 8]};
limited = scheduleThreeUAVs(routes,1,0.6,2);
verifyEmpty(tc,limited.After);
fleet = scheduleThreeUAVs(routes,1,0.6,3);
verifyEqual(tc,sort(fleet.After.Delays),[0 1 2]);
verifyEqual(tc,fleet.After.Delays(3),0); % Longest route leaves first on a tie.
verifyEqual(tc,fleet.After.Minimum,sqrt(0.5),"AbsTol",1e-12);
verifyEqual(tc,min(fleet.After.Separation),fleet.After.Minimum,"AbsTol",1e-12);
end

function testArrivalHoldThroughLastDelivery(tc)
routes = {[0 0 0; 1 0 0],[0 10 0; 5 10 0],[1 4 0; 1 0 0]};
flight = evaluateFlightSchedule(routes,[0 3 0],1,1);
verifyEqual(tc,flight.Time(end),8);
verifyEqual(tc,flight.ConflictDuration,[0; 5; 0],"AbsTol",1e-12);
verifyEqual(tc,flight.Positions{1}(end,:),routes{1}(end,:));
verifyEqual(tc,flight.Positions{2}(1,:),routes{2}(1,:));
fleet = scheduleThreeUAVs(routes,1,1,3);
verifyEmpty(tc,fleet.After);
end

function testAlreadySeparatedAtThreshold(tc)
routes = {[0 0 0; 5 0 0],[0 0 10; 5 0 10],[0 0 20; 5 0 20]};
fleet = scheduleThreeUAVs(routes,8,10,0);
verifyEqual(tc,fleet.After,fleet.Before);
verifyEqual(tc,fleet.After.PairMinimum,[10; 20; 10]);
end

function testIndividualSpeeds(tc)
routes = {[-2 0 0; 2 0 0],[0 -1 0; 0 1 0]};
flight = evaluateFlightSchedule(routes,[0 0],[2 1],1);
verifyEqual(tc,flight.ArrivalTimes,[2 2]);
verifyEqual(tc,flight.Minimum,0,"AbsTol",1e-12);
verifyEqual(tc,flight.ClosestTime,1,"AbsTol",1e-12);
verifyError(tc,@() evaluateFlightSchedule(routes,[0 0],[1 2 3],1),"UAV:Schedule:Speed");
end

function testRepeatableDisturbances(tc)
routes = {[0 0 0; 5 0 0],[0 0 10; 5 0 10],[0 0 20; 5 0 20]};
before = rng;
t = runTimingTrials(routes,[1 0 0],10);
verifyEqual(tc,rng,before);
verifyEqual(tc,t,runTimingTrials(routes,[1 0 0],10));
verifySize(tc,t.Error_s,[100 3]);
verifyLessThanOrEqual(tc,abs(t.Error_s),1);
verifyLessThanOrEqual(tc,abs(t.Speed_mps-8),1);
verifyEqual(tc,min(t.Departure_s,[],2),zeros(100,1));
verifyEqual(tc,diff(t.Departure_s,1,2),diff(t.Error_s+[1 0 0],1,2),"AbsTol",1e-12);
verifyFalse(tc,any(t.LinearViolation));
verifyFalse(tc,any(t.LimitedViolation));
verifyFalse(tc,any(t.RetimedViolation));
verifyFalse(tc,any(t.RobustViolation));
verifyEqual(tc,t.RobustDeparture_s,t.RetimedDeparture_s);
verifyEqual(tc,t.RobustMin_m,t.RetimedMin_m);
verifyEqual(tc,diff(t.RetimedDeparture_s,1,2),diff(t.Error_s,1,2),"AbsTol",1e-12);
limited = evaluateConstrainedSchedule(routes,t.Departure_s(1,:),t.Speed_mps(1,:),2,60);
verifyEqual(tc,t.LimitedMin_m(1),limited.Minimum);
end
