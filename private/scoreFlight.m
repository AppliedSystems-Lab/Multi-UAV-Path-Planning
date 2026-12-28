function [minimum,closest,peer,invalid] = scoreFlight(flight,seed,durations,truth,sv)
[actual,errors] = evaluateWindTrial(flight,seed,ReferenceDurations=durations);
encounter = movingSeparation(flight,truth,errors);
minimum = encounter.Minimum;
closest = encounter.Time;
peer = actual.Combined.Minimum;
xyz = vertcat(actual.Combined.Positions{:});
invalid = ~all(isStateValid(sv,[xyz repmat([1 0 0 0],size(xyz,1),1)]));
end
