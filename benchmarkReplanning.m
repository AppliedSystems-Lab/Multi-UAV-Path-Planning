function [summary,fig] = benchmarkReplanning()
%BENCHMARKREPLANNING Rebuild the versioned Budapest comparison from flight inputs.
sets = ["Primary","Validation","Fresh"];
data = cell(numel(sets),1);
for j = 1:numel(sets)
    fprintf("Running %s (100 matched flights)\n",sets(j))
    [t,logs] = runReplanningSet(10000*(j+1));
    data{j} = analyzeReplanningSet(t,logs,sets(j));
end
[summary,fig] = exportReplanningBenchmark(vertcat(data{:}));
end
