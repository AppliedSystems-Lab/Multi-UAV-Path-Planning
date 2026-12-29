function tests = testFlightReplay
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
[tc.TestData.summary,tc.TestData.traces] = verifyFlightReplay(UseSimulink=false);
end

function testDiversionReference(tc)
c = tc.TestData.traces(1).Input;
idx = ismember(c.Time,[0 7 16 20 25 34 35.5 44.5]);
verifyEqual(tc,c.X(idx,:),[0 0 0;0 0 12;40 0 12;56 0 12;56 0 12; ...
    56 40 12;56 40 12;96 40 12],AbsTol=1e-10);
verifyEqual(tc,c.V(c.Time==c.Command,:),[8 0 0]);
verifyEqual(tc,c.V(c.Time>=20 & c.Time<=25,:),zeros(51,3));
verifyEqual(tc,c.A(c.Time==c.Depart,:),[0 2 0]);
end

function testResponseAndStop(tc)
s = tc.TestData.summary;
verifyEqual(tc,s.PredictedDelay_s,0.5*ones(4,1),AbsTol=1e-10);
verifyEqual(tc,s.ReplayDelay_s,0.7*ones(4,1),AbsTol=1e-10);
verifyEqual(tc,s.PredictedBrake_m,16*ones(4,1),AbsTol=1e-10);
verifyEqual(tc,s.ReplayBrake_m,[16.021;16.021;16.021;17.257],AbsTol=0.001);
verifyEqual(tc,s.PredictedPeak_m(1:2),[0;0]);
verifyEqual(tc,s.ReplayPeak_m(1:2),[0.302;0.302],AbsTol=0.001);
end

function testMatchedGustAndSaturation(tc)
s = tc.TestData.summary;
t = tc.TestData.traces;
verifyEqual(tc,t(3).Input.Wind,t(4).Input.Wind);
verifyEqual(tc,t(3).Input.X,t(4).Input.X);
verifyEqual(tc,t(3).PredictedError,t(4).PredictedError);
verifyEqual(tc,s.PredictedPeak_m(3),2.504,AbsTol=0.001);
verifyEqual(tc,s.Saturated_s(1:3),zeros(3,1));
verifyGreaterThan(tc,s.Saturated_s(4),0);
verifyLessThan(tc,s.ReplayPeak_m(3),4);
verifyGreaterThan(tc,s.ReplayPeak_m(4),16);
end

function testPayloadAndEnergy(tc)
s = tc.TestData.summary;
% 7 s climb, 4.5 s turning, 29 s cruise and 9 s hovering.
base = (7*700+4.5*530+29*460+9*500)/3600;
verifyEqual(tc,s.Predicted_Wh,base+s.Payload_kg*70*49.5/3600,AbsTol=1e-10);
verifyEqual(tc,s.Replay_Wh(4),8.5238,AbsTol=0.0001);
verifyGreaterThan(tc,s.Replay_Wh,s.Predicted_Wh);
end
