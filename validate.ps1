# Finite desktop check. Run from PowerShell with JDK 25 selected.
$ErrorActionPreference = 'Stop'
Push-Location $PSScriptRoot
$oldRepeat=$env:FRC_REPEAT_AUTO
$oldOff=$env:FRC_NO_PLANNER
$planner="true"
$oldOffset=$env:FRC_SIM_OFFSET
$oldRed=$env:FRC_SIM_RED
$oldVision=$env:FRC_SIM_VISION
$oldConfig=$env:FRC_SIM_CONFIG
$oldJava = $env:JAVA_HOME
$oldReplay = $env:AKIT_LOG_PATH
function Gradle {
    & .\gradlew.bat --console plain "-Ppathplanner=$planner" @args
    if ($LASTEXITCODE -ne 0) { throw "Gradle failed ($LASTEXITCODE)" }
}
try {
    $env:AKIT_LOG_PATH = $null
    $localJdk = Join-Path $PSScriptRoot ".tools\jdk-25.0.5.1+2"
    if (Test-Path "$localJdk\bin\java.exe") { $env:JAVA_HOME = $localJdk }
    Gradle clean build verifySystemcore '-Pquestnav=off'
    Gradle clean build verifySystemcore listDeployFiles
    Gradle deploy --dry-run
    $env:FRC_SIM_CONFIG = (Resolve-Path config/SIM.properties).Path
    foreach ($scenario in 'blue','vision','offset','red','standalone') {
        $env:FRC_REPEAT_AUTO = ($scenario -eq 'blue').ToString().ToLowerInvariant()
        $env:FRC_NO_PLANNER = ($scenario -eq 'standalone').ToString().ToLowerInvariant()
        if ($scenario -eq 'standalone') {
            $planner="false"
            Gradle build verifySystemcore listDeployFiles
            Gradle deploy --dry-run
        }
        $env:FRC_SIM_RED = ($scenario -eq 'red').ToString().ToLowerInvariant()
        $env:FRC_SIM_OFFSET = ($scenario -eq 'offset').ToString().ToLowerInvariant()
        $env:FRC_SIM_VISION = ($scenario -in 'vision','offset').ToString().ToLowerInvariant()
        Write-Host "Simulation and replay ($scenario)"
        $env:AKIT_LOG_PATH = $null
        $before = @(Get-ChildItem logs -File -Filter '*.wpilog' -ErrorAction SilentlyContinue | ForEach-Object FullName)
        Gradle run -Psmoke
        $new = @(Get-ChildItem logs -File -Filter '*.wpilog' | Where-Object { $_.FullName -notin $before })
        if ($new.Count -ne 1) { throw 'Expected one new simulation log' }
        $original = $new[0].FullName
        $replayed = Join-Path $new[0].DirectoryName ($new[0].BaseName + '_replay.wpilog')
        $env:AKIT_LOG_PATH = $original
        Gradle run
        Gradle checkLog "-Poriginal=$original" "-Preplayed=$replayed"
    }
} finally {
    $env:AKIT_LOG_PATH = $oldReplay
    $env:JAVA_HOME = $oldJava
    $env:FRC_SIM_CONFIG=$oldConfig
    $env:FRC_SIM_RED=$oldRed
    $env:FRC_SIM_VISION=$oldVision
    $env:FRC_SIM_OFFSET=$oldOffset
    $env:FRC_NO_PLANNER=$oldOff
    $env:FRC_REPEAT_AUTO=$oldRepeat
    Pop-Location
}

