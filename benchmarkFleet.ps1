# A separate process for each fleet keeps the Windows peak counters independent.
$ErrorActionPreference = 'Stop'
Push-Location -LiteralPath $PSScriptRoot
try {
    foreach ($count in 10, 25, 50) {
        matlab -batch "set(groot,'defaultFigureVisible','off'); row=measureFleetSimulation($count); disp(row); save('cache/budapest/fleet$count.mat','row')"
        if ($LASTEXITCODE -ne 0) { throw "Benchmark failed for $count aircraft." }
    }
    matlab -batch "set(groot,'defaultFigureVisible','off'); checks=verifyFleetEvents(); [runs,fig]=summarizeFleetSimulation(); writetable(checks,'Results/Budapest_Fleet_Accuracy.csv'); writetable(runs,'Results/Budapest_Fleet_Performance.csv'); exportgraphics(fig,'Results/figures/Budapest_Fleet_Performance.png',Resolution=130)"
    if ($LASTEXITCODE -ne 0) { throw 'Fleet validation failed.' }
}
finally {
    Pop-Location
}
