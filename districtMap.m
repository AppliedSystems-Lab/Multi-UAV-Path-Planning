function map = districtMap()
%DISTRICTMAP Project the bundled OpenStreetMap ways onto a flat local datum.
root = fileparts(mfilename("fullpath"));
t = readtable(fullfile(root,"Geo_data","District.csv"),TextType="string");
map.Origin = [47.4990 19.0775 0];
map.Bounds = [-1000 1000;-1000 1000];
xyz = lla2enu([t.Latitude t.Longitude zeros(height(t),1)],map.Origin,"ellipsoid");
first = find([true;diff(t.Way)~=0 | t.Type(2:end)~=t.Type(1:end-1)]);
lengths = diff([first;height(t)+1]);
ways = mat2cell(xyz(:,1:2),lengths,2);
build = t.Type(first)=="building";
roof = t.Height_m(first);
levels = t.Levels(first);
infer = ~(roof>0) & levels>0;
roof(infer) = 3*levels(infer);
roof(~(roof>0)) = 12;
lo = cellfun(@(v) min(v,[],1),ways,UniformOutput=false);
hi = cellfun(@(v) max(v,[],1),ways,UniformOutput=false);
boxes = [vertcat(lo{:}) vertcat(hi{:}) roof];
inside = all(boxes(:,1:2)<=map.Bounds(:,2)' & boxes(:,3:4)>=map.Bounds(:,1)',2);
map.Buildings = ways(build & inside);
map.Boxes = boxes(build & inside,:);
map.Roads = ways(~build & inside);
map.RoadType = t.Type(first(~build & inside));
end
