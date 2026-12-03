$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Windows.Forms
try {
    $address = Get-NetIPAddress -InterfaceAlias 'WLAN' -AddressFamily IPv4 |
        Where-Object { $_.IPAddress -notlike '169.254.*' -and $_.AddressState -eq 'Preferred' } |
        Select-Object -First 1 -ExpandProperty IPAddress
    if (-not $address) { throw '未找到 WLAN 的有效 IPv4 地址，请先连接无线局域网。' }
    $url = "http://${address}:8000"
    [System.Windows.Forms.Clipboard]::SetText($url)
    [void][System.Windows.Forms.MessageBox]::Show("局域网访问地址：`r`n`r`n$url`r`n`r`n地址已复制，可直接粘贴发给同一局域网的其他人。`r`n请先通过桌面的启动快捷方式运行平台。`r`n所有人共同操作同一个仿真实例。", '仿真平台局域网地址')
} catch {
    [void][System.Windows.Forms.MessageBox]::Show($_.Exception.Message, '无法获取局域网地址')
    exit 1
}
