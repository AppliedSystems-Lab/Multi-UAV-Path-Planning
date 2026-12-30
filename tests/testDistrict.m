function tests = testDistrict
tests = functiontests(localfunctions);
end

function setupOnce(tc)
root = fileparts(fileparts(mfilename("fullpath")));
tc.applyFixture(matlab.unittest.fixtures.PathFixture(root))
tc.TestData.published = readtable(fullfile(root,"Results","District_days.csv"));
[days,net,map] = compareDistrict(24019);
tc.TestData.days = days;
tc.TestData.net = net;
tc.TestData.map = map;
end

function testWorkloadSize(tc)
before = rng;
o = budapestDayOrders(24019,10000,86400,20,4);
verifyEqual(tc,rng,before)
verifyEqual(tc,unique(o.Route),(1:80)')
verifyEqual(tc,o.Hub,ceil(o.Route/4))
verifyEqual(tc,nnz(o.Urgent),500)
verifyEqual(tc,budapestDayOrders(17),budapestDayOrders(17,2000,86400,5,3))
end

function testCoverageAndDetours(tc)
net = tc.TestData.net;
verifySize(tc,net.Hubs,[20 3])
verifySize(tc,net.Pads,[60 3])
verifyEqual(tc,unique(net.Destination),(1:60)')
verifyTrue(tc,all(net.MapClear))
verifyGreaterThan(tc,nnz(cellfun(@(v) size(v,1)>7,net.Routes)),0)
% Cross-check sampled positions against the inflated building volumes.
b = tc.TestData.map.Boxes;
for i = 1:numel(net.Routes)
    v = net.Routes{i};
    verifyEqual(tc,v(1,:),net.Hubs(ceil(i/4),:))
    verifyEqual(tc,v((end+1)/2,:),net.Pads(net.Destination(i),:))
    verifyEqual(tc,v,flipud(v))
    near = b(all(b(:,1:2)<=max(v(:,1:2))+4 & b(:,3:4)>=min(v(:,1:2))-4,2),:);
    for j = 2:(size(v,1)+1)/2
        t = linspace(0,1,1+ceil(norm(v(j,:)-v(j-1,:))))';
        p = v(j-1,:)+t.*(v(j,:)-v(j-1,:));
        hit = p(:,1)>=near(:,1)'-4 & p(:,1)<=near(:,3)'+4 & ...
            p(:,2)>=near(:,2)'-4 & p(:,2)<=near(:,4)'+4 & p(:,3)<=near(:,5)'+4;
        verifyFalse(tc,any(hit,"all"))
    end
end
end

function testPairedResults(tc)
d = tc.TestData.published;
verifyEqual(tc,d.Seed,repelem((24001:24100)',2))
verifyEqual(tc,d.Ports,repmat([20;40],100,1))
verifyTrue(tc,all(d.Requests==10000 & d.Aircraft==100))
verifyTrue(tc,all(d.Minimum_m>=18 & d.ReserveFailures==0 & ...
    d.MapViolations==0 & d.SeparationViolations==0))
verifyEqual(tc,tc.TestData.days{:,:},d{d.Seed==24019,:},AbsTol=1e-7)
end
