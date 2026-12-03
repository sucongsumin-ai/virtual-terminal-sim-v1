param(
    [int]$Port = 8000,
    [switch]$RebuildFrontend,
    [switch]$CheckOnly,
    [string]$PlatformBroker = "",
    [string]$PlatformNodeId = "virtual-robot-node-01",
    [string]$PlatformUsername = "",
    [string]$PlatformPassword = ""
)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $Root

$VenvSite = Join-Path $Root ".venv\Lib\site-packages"
$DistIndex = Join-Path $Root "frontend\dist\index.html"
$Python = Join-Path $Root ".venv\Scripts\python.exe"
if (-not (Test-Path $Python)) { $Python = "python" }

Write-Host "=== Virtual Terminal Simulation System (V1) ===" -ForegroundColor Cyan

if (-not (Test-Path $VenvSite)) {
    New-Item -ItemType Directory -Force -Path $VenvSite | Out-Null
}

$env:PYTHONPATH = "$Root;$VenvSite"
if ($PlatformBroker) {
    $env:PLATFORM_V2_BROKER = $PlatformBroker
    $env:PLATFORM_V2_NODE_ID = $PlatformNodeId
    if ($PlatformUsername) { $env:PLATFORM_V2_USERNAME = $PlatformUsername }
    if ($PlatformPassword) { $env:PLATFORM_V2_PASSWORD = $PlatformPassword }
    Write-Host "[MQTT] platform/v2 bridge enabled -> $PlatformBroker (node_id=$PlatformNodeId)" -ForegroundColor Cyan
}

Write-Host "[1/3] Checking backend dependencies..." -ForegroundColor Yellow
& $Python -c "import fastapi, uvicorn, pydantic, paho.mqtt.client" 2>$null
if ($LASTEXITCODE -ne 0) {
    Write-Host "[1/3] Installing backend dependencies into .venv\Lib\site-packages ..." -ForegroundColor Yellow
    & $Python -m pip install --target $VenvSite -r backend\requirements.txt
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

if ($RebuildFrontend -or -not (Test-Path $DistIndex)) {
    Write-Host "[2/3] Building frontend (React + Vite + Three.js)..." -ForegroundColor Yellow
    Push-Location (Join-Path $Root "frontend")
    try {
        if (-not (Test-Path "node_modules")) {
            npm install
            if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        }
        npm run build
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    } finally {
        Pop-Location
    }
} else {
    Write-Host "[2/3] Frontend dist ready: $DistIndex" -ForegroundColor Green
}

if (-not (Test-Path $DistIndex -PathType Leaf)) {
    throw "Missing frontend build: $DistIndex"
}

if ($CheckOnly) {
    Write-Host "[CheckOnly] Environment & build artifacts verified OK." -ForegroundColor Green
    exit 0
}

Write-Host "[3/3] Starting FastAPI server at http://localhost:$Port ..." -ForegroundColor Green
Write-Host "Press Ctrl+C to stop." -ForegroundColor DarkGray
& $Python -m uvicorn backend.main:app --host 0.0.0.0 --port $Port
exit $LASTEXITCODE
