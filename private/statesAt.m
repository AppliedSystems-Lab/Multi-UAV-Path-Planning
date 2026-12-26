function [x,v,a] = statesAt(p,t)
idx = discretize(t,[p.Time; Inf]);
dt = t-p.Time(idx);
a = p.Acceleration(idx,:);
v = p.Velocity(idx,:)+dt.*a;
x = p.Position(idx,:)+dt.*(p.Velocity(idx,:)+0.5*dt.*a);
end
