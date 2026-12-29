function result = measureDistrictSurvey(tiles,forceRebuild)
%MEASUREDISTRICTSURVEY Measure one map in a new MATLAB process on Windows.
% Use benchmarkDistricts.ps1 to isolate all four process memory peaks.
arguments
    tiles (1,1) double {mustBeMember(tiles,[1 2])}
    forceRebuild (1,1) logical
end
process = System.Diagnostics.Process.GetCurrentProcess();
startMiB = double(process.WorkingSet64)/2^20;
args = {};
if tiles==2
    args = {'Region',surveyRegion(EastEdges_m=[-150 150 450])};
end
[~,h,~,~,info] = budapestSurvey(args{:},ForceRebuild=forceRebuild);
process.Refresh()
peakMiB = double(process.PeakWorkingSet64)/2^20;
assert(info.Hit==~forceRebuild,"Unexpected cache status. Run the fresh measurement first.")
label = "warm";
if forceRebuild
    label = "cold";
end
file = fullfile(fileparts(info.File),"metrics"+tiles+label+".mat");
save(file,"info","h","startMiB","peakMiB")
result = table(tiles,info.Hit,info.Seconds,startMiB,peakMiB, ...
    VariableNames=["Tiles","CacheHit","Preparation_s","StartMiB","PeakMiB"]);
end
