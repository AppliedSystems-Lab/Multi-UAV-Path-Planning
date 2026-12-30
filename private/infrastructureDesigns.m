function designs = infrastructureDesigns()
% Single-factor sweeps against the 100-aircraft, 20-port reference,
% followed by paired capacity choices at all three sets of coordinates.
names = ["Reference";"Central";"Offset"];
dims = [100 20;15 5;20 10;25 10;30 15];
variants = repelem((1:height(dims))',3);
layout = repmat(names,height(dims),1);
sizes = [dims(variants,:);[10;15;20;25;30;40;50;75] repmat(20,8,1); ...
    repmat(100,3,1) [5;10;15]];
layout = [layout;repmat(names(1),11,1)];
group = ["Reference";"Placement";"Placement";repmat("Combined",12,1); ...
    repmat("Fleet",8,1);repmat("Charging",3,1)];
designs = table(group,layout,sizes(:,1),sizes(:,2), ...
    VariableNames=["Factor","Layout","Aircraft","Ports"]);
end
