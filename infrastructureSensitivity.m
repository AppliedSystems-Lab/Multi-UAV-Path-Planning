function result = infrastructureSensitivity(designs)
%INFRASTRUCTURESENSITIVITY Exact lower envelope of daily cost + price * loss.
% Return the least expensive design over each nonnegative price interval.
cost = designs.Daily_EUR;
loss = designs.Loss;
crossings = (cost-cost')./(loss'-loss);
edges = unique([0;crossings(isfinite(crossings) & crossings>0)]);
% The last interval extends beyond the largest finite intersection.
probe = [(edges(1:end-1)+edges(2:end))/2;edges(end)+max(1,edges(end))];
[~,best] = min(cost+loss.*probe',[],1);
change = [true;diff(best(:))~=0];
start = edges(change);
result = designs(best(change),["Stage","Layout","Aircraft","Ports","Daily_EUR","Loss"]);
result.From_EUR = start;
result.To_EUR = [start(2:end);Inf];
end
