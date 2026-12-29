# Run from the repository root. Process peaks include MATLAB startup.
$ErrorActionPreference = 'Stop'
Push-Location -LiteralPath $PSScriptRoot
try {
    foreach ($tiles in 1, 2) {
        foreach ($refresh in 'true', 'false') {
            matlab -batch "disp(measureDistrictSurvey($tiles,$refresh))"
            if ($LASTEXITCODE -ne 0) { throw "Survey failed for $tiles tile(s)." }
        }
    }
    matlab -batch "set(groot,'defaultFigureVisible','off'); [report,fig]=verifyDistricts(); writetable(report,'Results/Budapest_Districts.csv'); exportgraphics(fig,'Results/figures/Budapest_Districts.png',Resolution=130); disp(report)"
    if ($LASTEXITCODE -ne 0) { throw 'District verification failed.' }
}
finally {
    Pop-Location
}
