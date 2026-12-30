function orders = budapestDayOrders(seed,count,duration,hubs,perHub)
%BUDAPESTDAYORDERS Synthetic demand with contiguous route IDs per hub.
arguments
    seed (1,1) double {mustBeInteger,mustBeNonnegative,mustBeLessThan(seed,4294967296)}
    count (1,1) double {mustBeInteger,mustBePositive} = 2000
    duration (1,1) double {mustBePositive,mustBeInteger} = 86400
    hubs (1,1) double {mustBePositive,mustBeInteger} = 5
    perHub (1,1) double {mustBePositive,mustBeInteger} = 3
end
stream = RandStream('mt19937ar','Seed',seed);
weights = [1 1 1 1 1 2 4 7 11 9 6 8 10 7 5 5 8 12 13 10 7 4 2 1];
hour = discretize(rand(stream,count,1),[0 cumsum(weights)/sum(weights)])-1;
arrival = sort(floor(duration*(hour+rand(stream,count,1))/24));
route = randi(stream,hubs*perHub,count,1);
payload = randi(stream,[2 20],count,1)/10;
urgent = false(count,1);
urgent(randperm(stream,count,round(count*0.05))) = true;
deadline = arrival+480-300*urgent;
orders = table((1:count)',arrival,deadline,urgent,payload,ceil(route/perHub),route, ...
    VariableNames=["ID","Arrival_s","Deadline_s","Urgent","Payload_kg","Hub","Route"]);
end
