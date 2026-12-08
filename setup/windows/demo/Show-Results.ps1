#Requires -Version 7.0
[CmdletBinding()]
param(
    [string]$RunDirectory,
    [switch]$NoOpen
)

$ErrorActionPreference = 'Stop'
$runRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../../../runs/windows'))

function Read-LocalJson([string]$Path) {
    $file = Get-Item -LiteralPath $Path -Force -ErrorAction SilentlyContinue
    if ($file -and -not $file.PSIsContainer -and -not ($file.Attributes -band [IO.FileAttributes]::ReparsePoint)) {
        Get-Content -LiteralPath $file.FullName -Raw | ConvertFrom-Json -AsHashtable
    }
}

function Test-LocalDirectory([string]$Path) {
    $item = Get-Item -LiteralPath $Path -Force -ErrorAction SilentlyContinue
    $item -and $item.PSIsContainer -and -not ($item.Attributes -band [IO.FileAttributes]::ReparsePoint)
}

function ConvertTo-HtmlText($Value) {
    [Net.WebUtility]::HtmlEncode([string]$Value)
}

function ConvertTo-LocalHref([string]$Path) {
    $relative = [IO.Path]::GetRelativePath($run.FullName, $Path)
    (($relative -split '[\\/]') | ForEach-Object { [Uri]::EscapeDataString($_) }) -join '/'
}

function New-OutcomeTable($Rows) {
    $body = foreach ($row in $Rows) {
        $controller = ConvertTo-HtmlText $row.algorithm
        $seed = if ($null -ne $row.training_seed) { " (seed $([int]$row.training_seed))" }
        $rate = ([double]$row.success_rate).ToString('P1', [Globalization.CultureInfo]::InvariantCulture)
        "<tr><th scope='row'>$controller$seed</th><td>$([int]$row.success) / $([int]$row.episodes)</td><td>$rate</td><td>$([int]$row.collision)</td><td>$([int]$row.timeout)</td></tr>"
    }
    "<table><thead><tr><th>Controller</th><th>Successes</th><th>Success rate</th><th>Collisions</th><th>Timeouts</th></tr></thead><tbody>$($body -join '')</tbody></table>"
}

if ($RunDirectory) {
    if (-not (Test-LocalDirectory $RunDirectory)) { throw "A Windows run directory was not found at '$RunDirectory'." }
    $run = Get-Item -LiteralPath $RunDirectory -Force
    if ($run.Parent.FullName -ne $runRoot) { throw "Select a run directly under '$runRoot'." }
    $manifest = Read-LocalJson (Join-Path $run.FullName 'run-summary.json')
    if ($manifest.status -ne 'completed') { throw "Run '$($run.Name)' has no completed Windows summary." }
} else {
    if (-not (Test-LocalDirectory $runRoot)) { throw "Windows run directory not found at '$runRoot'. Run the Windows workflow first." }
    foreach ($candidate in (Get-ChildItem -LiteralPath $runRoot -Directory -Filter '*-full-*' | Sort-Object Name -Descending)) {
        if (-not (Test-LocalDirectory $candidate.FullName)) { continue }
        $candidateIsaac = Join-Path $candidate.FullName 'isaac'
        $candidateTest = Join-Path $candidateIsaac 'test'
        if (-not ((Test-LocalDirectory $candidateIsaac) -and (Test-LocalDirectory $candidateTest))) { continue }
        try {
            $manifest = Read-LocalJson (Join-Path $candidate.FullName 'run-summary.json')
            $candidateResult = Read-LocalJson (Join-Path $candidateTest 'results.json')
        } catch { continue }
        if ($manifest.mode -eq 'Full' -and $manifest.status -eq 'completed' -and $candidateResult.summary) {
            $run = $candidate
            break
        }
    }
    if (-not $run) { throw 'No completed Full Windows run with experiment results was found. Run the Windows workflow first.' }
}

$planar = Join-Path $run.FullName 'planar'
$isaac = Join-Path $run.FullName 'isaac'
$planarSections = if (Test-LocalDirectory $planar) {
    $openedProfile = $false
    foreach ($profile in (Get-ChildItem -LiteralPath $planar -Directory | Sort-Object Name)) {
        if (-not (Test-LocalDirectory $profile.FullName)) { continue }
        $report = Read-LocalJson (Join-Path $profile.FullName 'summary.json')
        if (-not $report.summaries) {
            $core = Read-LocalJson (Join-Path $profile.FullName 'test_report.json')
            if ($null -ne $core.tests_run) {
                $testLabel = if ($core.passed) { 'passed' } else { 'did not pass' }
                $source = ConvertTo-LocalHref (Join-Path $profile.FullName 'test_report.json')
                "<section><h3>Navigation and monitor checks</h3><p>$([int]$core.tests_run) checks $testLabel. <a href='$source'>Test report</a></p></section>"
            }
            continue
        }
        $profileName = ConvertTo-HtmlText ([string]$report.profile).ToUpperInvariant()
        $verificationPath = Join-Path $profile.FullName 'independent_verification.json'
        $verification = Read-LocalJson $verificationPath
        $audit = if ($verification) {
            $state = if ($verification.passed) { 'passed' } else { 'did not pass' }
            "Independent audit with $([int]$verification.count) checks $state. <a href='$(ConvertTo-LocalHref $verificationPath)'>Audit report</a>"
        }
        $plots = foreach ($plot in @(
            @{ Name = 'test_outcome_counts.png'; Label = 'Test episode outcomes' }
            @{ Name = 'training_validation_curves.png'; Label = 'Training and validation curves' }
            @{ Name = 'frozen_example_trajectories.png'; Label = 'Example navigation trajectories' }
        )) {
            $plotFile = Get-Item -LiteralPath (Join-Path $profile.FullName $plot.Name) -Force -ErrorAction SilentlyContinue
            if ($plotFile -and -not $plotFile.PSIsContainer -and -not ($plotFile.Attributes -band [IO.FileAttributes]::ReparsePoint)) {
                $src = ConvertTo-LocalHref $plotFile.FullName
                "<figure><a href='$src'><img src='$src' alt='$($plot.Label)' loading='lazy'></a><figcaption>$($plot.Label)</figcaption></figure>"
            }
        }
        $openFlag = if (-not $openedProfile) { ' open' }
        $openedProfile = $true
        $source = ConvertTo-LocalHref (Join-Path $profile.FullName 'summary.json')
        "<details$openFlag><summary>$profileName &middot; $([int]$report.episodes) episodes</summary>$(New-OutcomeTable $report.summaries)<p>$audit <a href='$source'>Episode summary</a></p><div class='plots'>$($plots -join '')</div></details>"
    }
}

$isaacSections = if (Test-LocalDirectory $isaac) {
    $smokeRows = foreach ($count in 1, 4) {
        $smokeDirectory = Join-Path $isaac "smoke-$count"
        if (-not (Test-LocalDirectory $smokeDirectory)) { continue }
        $source = Join-Path $smokeDirectory 'results.json'
        $smoke = Read-LocalJson $source
        if ($null -eq $smoke.passed) { continue }
        $resets = @($smoke.episodes | Where-Object reset_to_start).Count
        $status = if ($smoke.passed) { 'Passed' } else { 'Failed' }
        "<tr><th scope='row'>$count</th><td>$resets / $(@($smoke.episodes).Count)</td><td>$status</td><td><a href='$(ConvertTo-LocalHref $source)'>Test record</a></td></tr>"
    }
    if ($smokeRows) {
        "<section><h3>Scene reset checks</h3><table><thead><tr><th>Parallel environments</th><th>Successful resets</th><th>Status</th><th>Source</th></tr></thead><tbody>$($smokeRows -join '')</tbody></table></section>"
    }

    foreach ($suite in 'validation', 'test') {
        $suiteDirectory = Join-Path $isaac $suite
        if (-not (Test-LocalDirectory $suiteDirectory)) { continue }
        $source = Join-Path $suiteDirectory 'results.json'
        $result = Read-LocalJson $source
        if (-not $result.summary) { continue }
        $rows = foreach ($controller in $result.summary.Keys) {
            $result.summary[$controller] + @{ algorithm = $controller }
        }
        "<section><h3>$(ConvertTo-HtmlText $suite) layouts</h3>$(New-OutcomeTable $rows)<p><a href='$(ConvertTo-LocalHref $source)'>Episode results</a></p></section>"
    }

    $trainingDirectory = Join-Path $isaac 'train'
    if (Test-LocalDirectory $trainingDirectory) {
        $source = Join-Path $trainingDirectory 'results.json'
        $training = Read-LocalJson $source
        if ($null -ne $training.timesteps) {
            $seconds = ([double]$training.elapsed_seconds).ToString('N1', [Globalization.CultureInfo]::InvariantCulture)
            "<section><h3>PPO training</h3><p>$([int]$training.timesteps) transitions in $seconds seconds. <a href='$(ConvertTo-LocalHref $source)'>Training results</a></p></section>"
        }
    }

    $throughput = foreach ($benchmark in (Get-ChildItem -LiteralPath $isaac -Directory -Filter 'benchmark-*')) {
        if (-not (Test-LocalDirectory $benchmark.FullName)) { continue }
        $source = Join-Path $benchmark.FullName 'results.json'
        $timing = Read-LocalJson $source
        if ($null -ne $timing.transitions_per_second) {
            @{ NumEnvs = [int]$timing.num_envs; Throughput = [double]$timing.transitions_per_second; Source = $source }
        }
    }
    if ($throughput) {
        $rows = foreach ($timing in ($throughput | Sort-Object { $_.NumEnvs })) {
            $rate = $timing.Throughput.ToString('N1', [Globalization.CultureInfo]::InvariantCulture)
            "<tr><th scope='row'>$($timing.NumEnvs)</th><td>$rate</td><td><a href='$(ConvertTo-LocalHref $timing.Source)'>Benchmark record</a></td></tr>"
        }
        "<section><h3>Headless simulation throughput</h3><p>Direct goal rollout, including resets.</p><table><thead><tr><th>Parallel environments</th><th>Transitions per second</th><th>Source</th></tr></thead><tbody>$($rows -join '')</tbody></table></section>"
    }
}

if (-not ($planarSections -or $isaacSections)) { throw "Run '$($run.Name)' contains no supported experiment results." }

$navigation = @(
    if ($planarSections) { "<a href='#planar'>Planar tests</a>" }
    if ($isaacSections) { "<a href='#isaac'>Isaac Lab</a>" }
) -join ''
$main = @(
    if ($planarSections) { "<section id='planar'><h2>Planar tests</h2><p>Controller outcomes from 2D kinematic simulations.</p>$($planarSections -join '')</section>" }
    if ($isaacSections) { "<section id='isaac'><h2>Isaac Lab</h2><p>Fixed-altitude kinematic simulation.</p>$($isaacSections -join '')</section>" }
) -join ''
$runName = ConvertTo-HtmlText $run.Name
$mode = ConvertTo-HtmlText $manifest.mode
$completedSteps = @($manifest.steps | Where-Object status -EQ completed).Count
$page = @"
<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>WIA3002 Windows results</title>
  <style>
    :root{color-scheme:light;--ink:#132530;--muted:#425b67;--rule:#cad8df;--accent:#006565}
    *{box-sizing:border-box} body{margin:0;color:var(--ink);background:#f1f6f8;font:16px/1.56 "Segoe UI",sans-serif}
    header,main{width:min(100% - 2.2rem,76rem);margin:auto} header{padding:2.4rem 0 1.1rem}
    h1,h2,h3,p{margin:0 0 .6rem} h1{font-size:clamp(2rem,4vw,3.3rem);line-height:1.1} h2{font-size:1.65rem}
    header p,figcaption{color:var(--muted)} nav{display:flex;gap:1rem;flex-wrap:wrap;margin:1rem 0}
    main>section{background:white;border:1px solid var(--rule);padding:clamp(1rem,3vw,2rem);margin:0 0 1rem}
    main section section,details{margin-top:1rem} summary{cursor:pointer;font-weight:650;padding:.4rem 0}
    table{width:100%;border-collapse:collapse;margin:.7rem 0 1rem;font-variant-numeric:tabular-nums}
    td,th{text-align:left;border-bottom:1px solid var(--rule);padding:.46rem .58rem} thead{background:#edf5f7}
    a{color:var(--accent);text-underline-offset:3px} a:focus-visible,summary:focus-visible{outline:2px solid var(--accent);outline-offset:3px}
    .plots{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,22rem),1fr));gap:1rem}
    figure{margin:0;border:1px solid var(--rule);padding:.55rem} img{width:100%;display:block}
  </style>
</head>
<body>
  <header>
    <h1>WIA3002 Windows results</h1>
    <p>$mode run &middot; $completedSteps completed stages &middot; $runName</p>
    <nav aria-label="Result sections">$navigation<a href="run-summary.json">Run summary</a></nav>
  </header>
  <main>$main</main>
</body>
</html>
"@

$destination = Join-Path $run.FullName 'presentation.html'
$temporary = Join-Path $run.FullName ([IO.Path]::GetRandomFileName())
try {
    [IO.File]::WriteAllText($temporary, $page)
    [IO.File]::Move($temporary, $destination, $true)
} finally {
    [IO.File]::Delete($temporary)
}

if (-not $NoOpen) { Start-Process -FilePath $destination }
Write-Output $destination
