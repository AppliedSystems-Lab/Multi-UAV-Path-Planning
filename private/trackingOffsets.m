function [x,v,a] = trackingOffsets(t,forcing)
%TRACKINGOFFSETS Integrate the wind trial's held acceleration corrections.
x = zeros(size(forcing));
v = zeros(size(forcing));
a = zeros(size(forcing));
for i = 1:numel(t)
    a(i,:) = forcing(i,:)-2*v(i,:)-2*x(i,:);
    if i < numel(t)
        h = t(i+1)-t(i);
        x(i+1,:) = x(i,:)+h*(v(i,:)+0.5*h*a(i,:));
        v(i+1,:) = v(i,:)+h*a(i,:);
    end
end
end
