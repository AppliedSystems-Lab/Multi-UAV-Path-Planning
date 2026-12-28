function [minimum,time] = closestApproach(knots,x,v,a)
% Include all phase boundaries. For fractional time u in (0,1), find
% stationary points of ||r + b*u + c*u^2||^2 from its cubic derivative.
[minimum,idx] = min(vecnorm(x,2,2));
time = knots(idx);
if isscalar(knots)
    % A shift with no launches has just the initial parked positions.
    return
end
dt = diff(knots);
r = x(1:end-1,:);
b = v(1:end-1,:).*dt;
c = 0.5*a(1:end-1,:).*dt.^2;
coeff = [2*sum(c.^2,2), 3*sum(b.*c,2), ...
    sum(b.^2+2*r.*c,2), sum(r.*b,2)];
% The triangle inequality rules out intervals that cannot improve on
% the closest boundary. This keeps fine controller grids inexpensive.
possible = vecnorm(r,2,2)-vecnorm(b,2,2)-vecnorm(c,2,2) <= minimum;
for i = find(possible)'
    if coeff(i,1) == 0
        if coeff(i,3) == 0
            continue
        end
        u = -coeff(i,4)/coeff(i,3);
    else
        u = roots(coeff(i,:));
        u = real(u(abs(imag(u)) < 1e-9));
    end
    u = u(u>0 & u<1);
    if isempty(u)
        continue
    end
    [distance,j] = min(vecnorm(r(i,:)+u.*(b(i,:)+u.*c(i,:)),2,2));
    t = knots(i)+u(j)*dt(i);
    if distance < minimum || (distance == minimum && t < time)
        minimum = distance;
        time = t;
    end
end
end
