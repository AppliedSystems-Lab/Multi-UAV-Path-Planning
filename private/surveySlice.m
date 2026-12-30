function layer = surveySlice(r,map,z)
%SURVEYSLICE Classify one square metre per voxel in the layer containing z.
assert(map.Resolution==1)
layer.East = r.Bounds_m(1,1)+0.5:r.Bounds_m(1,2);
layer.North = r.Bounds_m(2,1)+0.5:r.Bounds_m(2,2);
[x,y] = meshgrid(layer.East,layer.North);
layer.Up = floor(z)+0.5;
state = checkOccupancy(map,[x(:) y(:) repmat(layer.Up,numel(x),1)]);
layer.State = reshape(state,size(x));
end
