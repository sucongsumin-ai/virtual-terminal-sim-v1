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
& $Python -c "import fastapi, uvicorn, pydantic, paho.mqtt.client, jsonschema" 2>$null
if ($LASTEXITCODE -ne 0) {
    Write-Host "[1/3] Installing backend dependencies into .venv\Lib\site-packages ..." -ForegroundColor Yellow
    & $Python -m pip install --target $VenvSite -r backend\requirements.txt
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

# dist 被 .gitignore 忽略、推送不带 dist：源码比 dist 新时必须重编，
# 否则演示看到的是旧界面（Antigravity 审查 P0-1：dist 停留在 12-09，
# 里面搜不到 link-compare）。只比较前端源码时间戳，不比较后端。
$DistStale = $false
if (Test-Path $DistIndex) {
    $DistTime = (Get-Item $DistIndex).LastWriteTime
    $SrcFiles = Get-ChildItem (Join-Path $Root "frontend\src") -Recurse -File -ErrorAction SilentlyContinue
    $SrcFiles += Get-Item (Join-Path $Root "frontend\package.json") -ErrorAction SilentlyContinue
    $SrcFiles += Get-ChildItem (Join-Path $Root "frontend") -Filter "vite.config.*" -File -ErrorAction SilentlyContinue
    $LatestSrc = ($SrcFiles | Sort-Object LastWriteTime -Descending | Select-Object -First 1).LastWriteTime
    if ($LatestSrc -and $LatestSrc -gt $DistTime) {
        $DistStale = $true
        Write-Host "[2/3] Frontend source newer than dist ($LatestSrc > $DistTime), rebuilding..." -ForegroundColor Yellow
    }
}

if ($RebuildFrontend -or $DistStale -or -not (Test-Path $DistIndex)) {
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
