<#
.SYNOPSIS
    Compiles and runs tb_hil_cosim.v across external/radar_3666 and external/emulator_3783.
    Automatically deduplicates shared primitives (UART_top, pulse_stretch) and excludes *_tb.v files.
.PARAMETER Simulator
    Choose 'icarus' (default) or 'modelsim'.
.PARAMETER Wave
    Open GTKWave automatically after simulation (Icarus only).
#>
param(
    [ValidateSet("icarus", "modelsim")]
    [string]$Simulator = "icarus",
    [switch]$Wave
)

$ErrorActionPreference = "Stop"

# Resolve repo root assuming script is in <root>/sim/ or <root>/
$RepoRoot = if (Test-Path "$PSScriptRoot\external") { $PSScriptRoot } else { Split-Path -Parent $PSScriptRoot }
$RadarRtlDir = Join-Path $RepoRoot "external\radar_3666\rtl"
$RadarIncDir = Join-Path $RadarRtlDir "common"
$EmuRtlDir   = Join-Path $RepoRoot "external\emulator_3783\rtl"
$BuildDir    = Join-Path $RepoRoot "sim_build"

# Locate tb_hil_cosim.v (checks root and sim/)
$TbFile = @(
    (Join-Path $RepoRoot "tb_hil_cosim.v"),
    (Join-Path $RepoRoot "sim\tb_hil_cosim.v")
) | Where-Object { Test-Path $_ } | Select-Object -First 1

if (-not $TbFile) {
    throw "tb_hil_cosim.v not found in $RepoRoot or $RepoRoot\sim"
}

New-Item -ItemType Directory -Force -Path $BuildDir | Out-Null

# 1. Gather all Radar RTL files (authoritative source for shared primitives)
$RadarFiles = Get-ChildItem -Path $RadarRtlDir -Recurse -Filter "*.v" |
    Where-Object { $_.Name -notmatch "_tb\.v$|^tb_" } |
    Select-Object -ExpandProperty FullName

# Track basenames already provided by Radar to prevent module redefinition
$RadarBaseNames = @{}
foreach ($f in $RadarFiles) {
    $RadarBaseNames[(Split-Path -Leaf $f).ToLower()] = $true
}

# 2. Gather Emulator RTL files, skipping testbenches and duplicate module filenames
$EmuFiles = Get-ChildItem -Path $EmuRtlDir -Recurse -Filter "*.v" |
    Where-Object {
        $name = $_.Name.ToLower()
        ($name -notmatch "_tb\.v$|^tb_") -and
        (-not $RadarBaseNames.ContainsKey($name)) -and
        ($name -notin @("uart_top.v", "uart_rx.v", "uart_tx.v", "pulse_stretch.v"))
    } |
    Select-Object -ExpandProperty FullName

# Write unified filelist (-f) for clean CLI invocation
$FileListPath = Join-Path $BuildDir "cosim_files.f"
$AllFiles = @($RadarFiles) + @($EmuFiles) + @($TbFile)
$AllFiles | Set-Content -Path $FileListPath -Encoding ASCII

Write-Host "Collected $($RadarFiles.Count) Radar RTL files, $($EmuFiles.Count) Emulator RTL files, and TB." -ForegroundColor Cyan

Push-Location $BuildDir
try {
    if ($Simulator -eq "icarus") {
        $OutVvp = Join-Path $BuildDir "hil_cosim.vvp"
        Write-Host "Compiling with Icarus Verilog..." -ForegroundColor Yellow
        & iverilog -g2001 -Wall -I "$RadarIncDir" -s tb_hil_cosim -o "$OutVvp" -f "$FileListPath"
        if ($LASTEXITCODE -ne 0) { throw "iverilog compilation failed." }

        Write-Host "Running simulation (vvp)..." -ForegroundColor Green
        & vvp "$OutVvp"
        if ($LASTEXITCODE -ne 0) { throw "vvp simulation failed." }

        if ($Wave -and (Test-Path (Join-Path $BuildDir "hil_cosim.vcd"))) {
            Start-Process gtkwave -ArgumentList "hil_cosim.vcd"
        }
    }
    elseif ($Simulator -eq "modelsim") {
        Write-Host "Compiling with ModelSim/Questa..." -ForegroundColor Yellow
        if (-not (Test-Path (Join-Path $BuildDir "work"))) {
            & vlib work
        }
        & vlog -vlog01compat "+incdir+$RadarIncDir" -f "$FileListPath"
        if ($LASTEXITCODE -ne 0) { throw "vlog compilation failed." }

        Write-Host "Running simulation (vsim -c)..." -ForegroundColor Green
        & vsim -c -do "run -all; quit -f" work.tb_hil_cosim
        if ($LASTEXITCODE -ne 0) { throw "vsim simulation failed." }
    }
}
finally {
    Pop-Location
}