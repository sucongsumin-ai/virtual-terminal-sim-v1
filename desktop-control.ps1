param(
    [ValidateSet('Start', 'Stop')][string]$Action = 'Start',
    [switch]$NoBrowser,
    [switch]$Quiet
)

$ErrorActionPreference = 'Stop'
$Root = $PSScriptRoot
$Python = Join-Path $Root '.venv\Scripts\python.exe'
$Url = 'http://localhost:8000'
$Runtime = Join-Path $Root 'runtime'
Add-Type -AssemblyName System.Windows.Forms
$mutex = New-Object System.Threading.Mutex($false, 'Local\VTS-Desktop-Control-8000')
$locked = $false

function Get-PlatformProcesses {
    $all = @(Get-CimInstance Win32_Process -Filter "Name='python.exe' OR Name='pythonw.exe'")
    $owned = @($all | Where-Object {
        $_.ExecutablePath -ieq $Python -and $_.CommandLine -match 'uvicorn\s+backend\.main:app'
    })
    do {
        $ids = @($owned | ForEach-Object { $_.ProcessId })
        $children = @($all | Where-Object { $_.ParentProcessId -in $ids -and $_.ProcessId -notin $ids })
        $owned += $children
    } while ($children.Count -gt 0)
    return $owned
}

function Test-Healthy {
    try {
        $health = Invoke-RestMethod 'http://127.0.0.1:8000/api/v1/health' -TimeoutSec 2
        return ($health.status -eq 'ok' -and $health.simulation_loop_alive -eq $true)
    } catch { return $false }
}

try {
    $locked = $mutex.WaitOne(60000)
    if (-not $locked) { throw '另一个启动或停止操作仍在进行，请稍后再试。' }
    $owned = @(Get-PlatformProcesses)
    if ($Action -eq 'Stop') {
        foreach ($proc in ($owned | Sort-Object ProcessId -Descending)) {
            Stop-Process -Id $proc.ProcessId -Force -ErrorAction SilentlyContinue
        }
        for ($i = 0; $i -lt 30; $i++) {
            if (@(Get-PlatformProcesses).Count -eq 0) { break }
            Start-Sleep -Milliseconds 200
        }
        if (@(Get-PlatformProcesses).Count -gt 0) { throw '进程尚未退出，请稍后重试。' }
        Write-Output '仿真平台已停止。'
        if (-not $Quiet) {
            [void][System.Windows.Forms.MessageBox]::Show('仿真平台已停止，可以关闭浏览器页面。', '仿真平台')
        }
    } else {
        if (-not (Test-Path $Python)) { throw "找不到项目 Python 环境：$Python" }
        if (-not (Test-Path (Join-Path $Root 'frontend\dist\index.html'))) { throw '缺少前端构建文件，请先运行 start.ps1。' }
        $listeners = @(Get-NetTCPConnection -LocalPort 8000 -State Listen -ErrorAction SilentlyContinue)
        $ownedIds = @($owned | ForEach-Object { $_.ProcessId })
        if (@($listeners | Where-Object { $_.OwningProcess -notin $ownedIds }).Count -gt 0) {
            throw '8000 端口被其他程序占用，未启动新实例。'
        }
        if ($owned.Count -eq 0) {
            New-Item -ItemType Directory -Force -Path $Runtime | Out-Null
            Start-Process -FilePath $Python -ArgumentList '-m','uvicorn','backend.main:app','--host','0.0.0.0','--port','8000' -WorkingDirectory $Root -WindowStyle Hidden -RedirectStandardOutput (Join-Path $Runtime 'server.log') -RedirectStandardError (Join-Path $Runtime 'server-error.log') | Out-Null
        }
        $ready = $false
        for ($i = 0; $i -lt 40; $i++) {
            if (Test-Healthy) { $ready = $true; break }
            Start-Sleep -Milliseconds 500
        }
        if (-not $ready) { throw "服务未正常启动，请查看 $Runtime\server-error.log" }
        Write-Output "仿真平台运行正常：$Url"
        if (-not $NoBrowser) {
            $shell = New-Object -ComObject WScript.Shell
            [void]$shell.Run($Url, 1, $false)
        }
    }
} catch {
    if (-not $Quiet) {
        [void][System.Windows.Forms.MessageBox]::Show($_.Exception.Message, '仿真平台操作失败', 'OK', 'Error')
    }
    Write-Error $_
    exit 1
} finally {
    if ($locked) { $mutex.ReleaseMutex() }
    $mutex.Dispose()
}
