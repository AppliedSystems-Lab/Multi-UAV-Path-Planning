function tests = testDispatchComparison
tests = functiontests(localfunctions);
end

function setupOnce(tc)
root = fileparts(fileparts(mfilename('fullpath')));
tc.applyFixture(matlab.unittest.fixtures.PathFixture(root));
tc.TestData.runs = readtable(fullfile(root,"Results","Budapest_Policy_Runs.csv"),TextType="string");
tc.TestData.orders = readtable(fullfile(root,"Results","Budapest_Policy_Orders.csv"),TextType="string");
end

function testMatchedOrdersAndMissingResponse(tc)
d = tc.TestData;
[summary,pairs] = summarizeDispatchPolicies(flipud(d.runs),d.orders);
verifyEqual(tc,pairs.Seed,(42:141)');
verifyEqual(tc,summary.Requests,[1300;1300]);
verifyEqual(tc,summary.Unserved+summary.Delivered,summary.Requests);
verifyEqual(tc,summary.ReserveBreaches,[0;0]);
shared = pairs.InjectedUrgentFirst & pairs.InjectedDeadlineFirst;
verifyEqual(tc,nnz(shared),47);
verifyTrue(tc,all(isnan(pairs.InjectedResponseDelta_s(~shared))));
verifyEqual(tc,pairs.InjectedResponseDelta_s(shared),zeros(47,1),AbsTol=1e-8);
verifyEqual(tc,sum(pairs.CommonOrdinary),656);
verifyEqual(tc,sum(pairs.UnservedDelta),summary.Unserved(1)-summary.Unserved(2));
for k = 1:height(summary)
    served = d.orders(d.orders.Policy==summary.Policy(k) & d.orders.Status=="delivered",:);
    verifyEqual(tc,summary.WhPerDelivery(k),mean(served.Flight_Wh),AbsTol=1e-9);
    standard = served.Priority=="standard";
    late = max(0,served.Dropoff_s(standard)-served.Deadline_s(standard));
    verifyEqual(tc,summary.OrdinaryLateness_s(k),mean(late),AbsTol=1e-8);
end
end

function testRejectMissingOrMismatchedInputs(tc)
d = tc.TestData;
verifyError(tc,@() summarizeDispatchPolicies(d.runs(2:end,:),d.orders),"UAV:Policy:Pairing");
d.orders.Payload_kg(1) = d.orders.Payload_kg(1)+0.1;
verifyError(tc,@() summarizeDispatchPolicies(d.runs,d.orders),"UAV:Policy:Pairing");
end

function testRejectMismatchedOutcomes(tc)
d = tc.TestData;
d.runs.Delivered(1) = d.runs.Delivered(1)+1;
verifyError(tc,@() summarizeDispatchPolicies(d.runs,d.orders),"UAV:Policy:Logs");
end
