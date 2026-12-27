# Finite desktop check. Run from PowerShell with JDK 25 selected.
$ErrorActionPreference = 'Stop'
Push-Location $PSScriptRoot
$oldAlign=$env:FRC_ALIGN_DEMO
$oldRepeat=$env:FRC_REPEAT_AUTO
$oldOff=$env:FRC_NO_PLANNER
$planner="true"
$oldOffset=$env:FRC_SIM_OFFSET
$oldRed=$env:FRC_SIM_RED
$oldVision=$env:FRC_SIM_VISION
$oldConfig=$env:FRC_SIM_CONFIG
$oldJava = $env:JAVA_HOME
$mirrorConfig=$null
$invalidConfig=$null
$oldInvalid=$env:FRC_INVALID_CONFIG
$oldReplay = $env:AKIT_LOG_PATH
function Gradle {
    & .\gradlew.bat --console plain "-Ppathplanner=$planner" @args
    if ($LASTEXITCODE -ne 0) { throw "Gradle failed ($LASTEXITCODE)" }
}
try {
    $env:AKIT_LOG_PATH = $null
    $localJdk = Join-Path $PSScriptRoot ".tools\jdk-25.0.5.1+2"
    if (Test-Path "$localJdk\bin\java.exe") { $env:JAVA_HOME = $localJdk }
    $layout = Get-Content dashboard/elastic-layout.json -Raw | ConvertFrom-Json
    $tab=$layout.tabs[0]
    $field=@($tab.grid_layout.containers | Where-Object type -eq 'Field')
    if ($layout.version -ne 1 -or $tab.name -ne 'Pre-match' -or $field.Count -ne 1 -or
        $field[0].properties.topic -ne '/AdvantageKit/RealOutputs/Dashboard/Field' -or
        $field[0].properties.coordinate_system -ne 'wall_blue') { throw 'Unexpected Elastic layout' }

    $ready=@($tab.grid_layout.containers | Where-Object { $_.type -eq 'Boolean Box' -and $_.properties.topic -eq '/AdvantageKit/RealOutputs/Dashboard/Ready' })
    if ($ready.Count -ne 1) { throw 'Missing Elastic readiness indicator' }
    $planner='false'
    Gradle clean build verifySystemcore '-Pquestnav=off'
    $scenarios = 'invalid','align','blue','vision','offset','red','mirrored','standalone'
    if (Test-Path -LiteralPath 'third_party/pathplanner/PathplannerLib-java-2027.0.0-alpha-7-commandsv3-2.jar' -PathType Leaf) {
        $planner='true'
        Gradle clean build verifySystemcore '-Pquestnav=off'
    } else {
        Write-Warning 'Pinned PathPlanner jar absent. Skipping planner builds and graph scenarios. Running both standalone builds, startup and checkout replay.'
        $scenarios = 'invalid','standalone'
    }
    Gradle clean build verifySystemcore listDeployFiles
    Gradle deploy --dry-run
    $simConfig = (Resolve-Path config/SIM.properties).Path
    $mirrorConfig = [IO.Path]::GetTempFileName()
    $mirrorText = (Get-Content -Raw $simConfig) -replace '(?m)^\s*fieldSymmetry\s*=.*$', ''
    [IO.File]::WriteAllText($mirrorConfig, $mirrorText + "`nfieldSymmetry=mirrored`n")
    $invalidConfig = [IO.Path]::GetTempFileName()
    [IO.File]::WriteAllText($invalidConfig, $mirrorText + "`ndriverStickTypo=true`n")
    foreach ($scenario in $scenarios) {
        $env:FRC_INVALID_CONFIG = ($scenario -eq 'invalid').ToString().ToLowerInvariant()
        $env:FRC_SIM_CONFIG = if ($scenario -eq 'invalid') { $invalidConfig } elseif ($scenario -eq 'mirrored') { $mirrorConfig } else { $simConfig }
        $env:FRC_ALIGN_DEMO = ($scenario -eq 'align').ToString().ToLowerInvariant()
        $env:FRC_REPEAT_AUTO = ($scenario -eq 'blue').ToString().ToLowerInvariant()
        $env:FRC_NO_PLANNER = ($scenario -eq 'standalone').ToString().ToLowerInvariant()
        if ($scenario -eq 'standalone' -and $planner -eq 'true') {
            $planner="false"
            Gradle build verifySystemcore listDeployFiles
            Gradle deploy --dry-run
        }
        $env:FRC_SIM_RED = ($scenario -in 'red','mirrored').ToString().ToLowerInvariant()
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
        # Replay must reproduce the bad setting from the log even with a good file.
        if ($scenario -eq 'invalid') { $env:FRC_SIM_CONFIG = $simConfig }
        Gradle run
        $expectedSymmetry = if ($scenario -eq 'mirrored') { 'MIRRORED' } else { 'ROTATIONAL' }
        Gradle checkLog "-Poriginal=$original" "-Preplayed=$replayed" "-PexpectedSymmetry=$expectedSymmetry"
    }
} finally {
    $env:AKIT_LOG_PATH = $oldReplay
    $env:JAVA_HOME = $oldJava
    $env:FRC_SIM_CONFIG=$oldConfig
    $env:FRC_INVALID_CONFIG=$oldInvalid
    $env:FRC_SIM_RED=$oldRed
    $env:FRC_SIM_VISION=$oldVision
    $env:FRC_SIM_OFFSET=$oldOffset
    $env:FRC_NO_PLANNER=$oldOff
    $env:FRC_ALIGN_DEMO=$oldAlign
    $env:FRC_REPEAT_AUTO=$oldRepeat
    Pop-Location
    if ($invalidConfig) { Remove-Item -LiteralPath $invalidConfig }
    if ($mirrorConfig) { Remove-Item -LiteralPath $mirrorConfig }
}

