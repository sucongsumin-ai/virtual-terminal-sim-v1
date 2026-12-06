param(
    [ValidateSet('Start', 'Stop')][string] $Action = 'Start',
    [string] $UpperRoot
)

$ErrorActionPreference = 'Stop'
$Runtime = Join-Path $PSScriptRoot 'runtime\linked-platforms'
$Worker = Join-Path $PSScriptRoot 'tools\linked_platform_worker.py'
$SimUrl = 'http://127.0.0.1:8000'
$UpperUrl = 'http://127.0.0.1:8791'
$Broker = '127.0.0.1:18883'
$Ports = @{ upper = @(8791, 18883); sim = @(8000) }
$Devices = @('ugv-01', 'ugv-02', 'dog-01')

function Get-StatePath($service) {
    Join-Path $Runtime "$service.json"
}

function Get-ManagedProcess($service) {
    $path = Get-StatePath $service
    if (-not (Test-Path -LiteralPath $path)) { return }
    $state = Get-Content -LiteralPath $path -Raw | ConvertFrom-Json
    if ($state.token -notmatch '^[a-f0-9]{32}$') { throw "Invalid control record: $path" }
    $stopFile = Join-Path $Runtime "$($state.token).stop"
    $process = Get-Process -Id $state.pid -ErrorAction SilentlyContinue
    if ($process -and [string]$process.StartTime.ToUniversalTime().Ticks -eq $state.start) {
        return [pscustomobject]@{ Process = $process; StopFile = $stopFile }
    }
    Remove-Item -LiteralPath $path
    if (Test-Path -LiteralPath $stopFile) { Remove-Item -LiteralPath $stopFile }
}

function Assert-PortsOwned($service, $owner, [switch] $Required) {
    $listeners = @(Get-NetTCPConnection -LocalPort ($Ports[$service]) -State Listen -ErrorAction SilentlyContinue)
    foreach ($listener in $listeners) {
        $listenerId = $listener.OwningProcess
        # A Windows venv launcher can own the Python child that binds the socket.
        for ($depth = 0; $owner -and $listenerId -gt 0 -and $listenerId -ne $owner.Process.Id -and $depth -lt 5; $depth++) {
            $child = Get-CimInstance Win32_Process -Filter "ProcessId=$listenerId"
            $listenerId = $child.ParentProcessId
        }
        if (-not $owner -or $listenerId -ne $owner.Process.Id) {
            throw "Port $($listener.LocalPort) is in use. Stop the process with its original launcher first."
        }
    }
    if ($Required -and @($listeners.LocalPort | Sort-Object -Unique).Count -ne $Ports[$service].Count) {
        throw "$service did not open all required ports."
    }
}

function Start-LinkedProcess($service, $python, $directory) {
    $token = [guid]::NewGuid().ToString('N')
    $stopFile = Join-Path $Runtime "$token.stop"
    $arguments = @('-B', ('"{0}"' -f $Worker), $service, ('"{0}"' -f $stopFile))
    $launch = @{
        FilePath = $python
        ArgumentList = $arguments
        WorkingDirectory = $directory
        WindowStyle = 'Hidden'
        PassThru = $true
        RedirectStandardOutput = Join-Path $Runtime "$service.out.log"
        RedirectStandardError = Join-Path $Runtime "$service.err.log"
    }
    $process = Start-Process @launch
    $statePath = Get-StatePath $service
    try {
        @{pid = $process.Id; start = [string]$process.StartTime.ToUniversalTime().Ticks; token = $token} |
            ConvertTo-Json -Compress | Set-Content -LiteralPath "$statePath.tmp" -Encoding Ascii
        Move-Item -LiteralPath "$statePath.tmp" -Destination $statePath -Force
    } catch {
        New-Item -ItemType File -Path $stopFile -Force | Out-Null
        throw
    } finally {
        if (Test-Path -LiteralPath "$statePath.tmp") { Remove-Item -LiteralPath "$statePath.tmp" }
    }
    [pscustomobject]@{ Process = $process; StopFile = $stopFile }
}

function Stop-LinkedProcess($service) {
    $owner = Get-ManagedProcess $service
    if (-not $owner) { return }
    New-Item -ItemType File -Path $owner.StopFile -Force | Out-Null
    if (-not $owner.Process.WaitForExit(45000)) {
        throw "$service has not finished stopping. See the logs in $Runtime and retry Stop."
    }
    Get-ManagedProcess $service | Out-Null
}

function Wait-UntilReady($service, $owner, [scriptblock] $probe) {
    $deadline = [DateTime]::UtcNow.AddSeconds(45)
    do {
        $owner.Process.Refresh()
        if ($owner.Process.HasExited) { throw "$service exited during startup. See $Runtime." }
        try {
            if (& $probe) { return }
        } catch {}
        Start-Sleep -Milliseconds 300
    } while ([DateTime]::UtcNow -lt $deadline)
    throw "$service did not become ready in 45 seconds. See $Runtime."
}

function Resolve-UpperRoot {
    if ($UpperRoot) { return (Resolve-Path -LiteralPath $UpperRoot).Path }
    $siblings = @(Get-ChildItem -LiteralPath (Split-Path -Parent $PSScriptRoot) -Directory |
        Where-Object { Test-Path -LiteralPath (Join-Path $_.FullName 'usrp_infra\cli.py') -PathType Leaf })
    if ($siblings.Count -ne 1) {
        throw 'Place one portable USRP platform next to vts-v1 or pass -UpperRoot with its directory.'
    }
    return $siblings[0].FullName
}

$mutex = New-Object System.Threading.Mutex($false, 'Local\VTS-Linked-Platforms-8000-8791-18883')
$locked = $false
$started = @{}
try {
    try { $locked = $mutex.WaitOne(5000) }
    catch [System.Threading.AbandonedMutexException] { $locked = $true }
    if (-not $locked) { throw 'Another linked-platform operation is running.' }
    New-Item -ItemType Directory -Path $Runtime -Force | Out-Null
    $owners = @{}
    foreach ($service in @('upper', 'sim')) {
        $owners[$service] = Get-ManagedProcess $service
        Assert-PortsOwned $service $owners[$service]
    }

    if ($Action -eq 'Stop') {
        # Leave virtual terminals online while the coordinator drains its tasks.
        Stop-LinkedProcess 'upper'
        Stop-LinkedProcess 'sim'
        foreach ($service in @('upper', 'sim')) { Assert-PortsOwned $service $null }
        Write-Host 'Both platforms and the MQTT broker stopped.'
        return
    }

    foreach ($service in @('upper', 'sim')) {
        if ($owners[$service] -and (Test-Path -LiteralPath $owners[$service].StopFile)) {
            throw "$service is stopping. Run Stop-Platforms.cmd and wait for it to finish."
        }
    }
    if (-not $owners['upper']) {
        $upperDir = Resolve-UpperRoot
        $upperPython = Join-Path $upperDir 'python\python.exe'
        if (-not (Test-Path -LiteralPath $upperPython -PathType Leaf) -or
            -not (Test-Path -LiteralPath (Join-Path $upperDir 'usrp_infra\cli.py') -PathType Leaf)) {
            throw 'UpperRoot must point to the portable USRP platform with its bundled Python.'
        }
    }
    if (-not $owners['sim']) {
        & powershell.exe -NoProfile -ExecutionPolicy Bypass -File (Join-Path $PSScriptRoot 'start.ps1') -CheckOnly
        if ($LASTEXITCODE -ne 0) { throw 'VTS environment or frontend build check failed.' }
        $simPython = Join-Path $PSScriptRoot '.venv\Scripts\python.exe'
        if (-not (Test-Path -LiteralPath $simPython -PathType Leaf)) {
            $simPython = (Get-Command python -CommandType Application | Select-Object -First 1).Source
        }
    }
    if (-not $owners['upper']) {
        $owners['upper'] = Start-LinkedProcess 'upper' $upperPython $upperDir
        $started['upper'] = $true
    }
    Wait-UntilReady 'Upper platform' $owners['upper'] {
        $null -ne (Invoke-RestMethod "$UpperUrl/snapshot" -TimeoutSec 2)
    }
    Assert-PortsOwned 'upper' $owners['upper'] -Required

    if (-not $owners['sim']) {
        $owners['sim'] = Start-LinkedProcess 'sim' $simPython $PSScriptRoot
        $started['sim'] = $true
    }
    Wait-UntilReady 'VTS and MQTT bridge' $owners['sim'] {
        $health = Invoke-RestMethod "$SimUrl/api/v1/health" -TimeoutSec 2
        $bridge = Invoke-RestMethod "$SimUrl/api/v1/platform-v2/status" -TimeoutSec 2
        if (-not ($health.simulation_loop_alive -and $bridge.enabled -and $bridge.connected -and $bridge.broker -eq $Broker)) {
            return $false
        }
        $nodes = Invoke-RestMethod "$UpperUrl/endpoints" -TimeoutSec 2
        $online = @($nodes | Where-Object { $_.online })
        return @($Devices | Where-Object { $_ -notin $online.node_id }).Count -eq 0
    }
    Assert-PortsOwned 'sim' $owners['sim'] -Required
    Write-Host "Upper platform: $UpperUrl/"
    Write-Host "VTS: $SimUrl/"
    Write-Host "MQTT $Broker connected. ugv-01, ugv-02, dog-01 are online."
} catch {
    $failure = $_
    try {
        foreach ($service in @('upper', 'sim')) {
            if ($started[$service]) { Stop-LinkedProcess $service }
        }
    } catch { Write-Warning $_.Exception.Message }
    [Console]::Error.WriteLine($failure.Exception.Message)
    exit 1
} finally {
    if ($locked) { $mutex.ReleaseMutex() }
    $mutex.Dispose()
}
