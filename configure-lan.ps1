$ErrorActionPreference = 'Stop'
$resultPath = Join-Path $PSScriptRoot 'runtime\lan-setup-result.json'
try {
    $name = 'VTS-LAN-TCP-8000-WLAN'
    $parameters = @{
        DisplayName = 'VTS 仿真平台 - WLAN 局域网 TCP 8000'
        Direction = 'Inbound'
        Action = 'Allow'
        Enabled = 'True'
        Profile = 'Any'
        Protocol = 'TCP'
        LocalPort = 8000
        RemoteAddress = 'LocalSubnet'
        InterfaceAlias = 'WLAN'
        EdgeTraversalPolicy = 'Block'
    }
    if (Get-NetFirewallRule -Name $name -ErrorAction SilentlyContinue) {
        Set-NetFirewallRule -Name $name @parameters | Out-Null
    } else {
        New-NetFirewallRule -Name $name @parameters | Out-Null
    }
    @{ success = $true; rule = $name; timestamp = (Get-Date).ToString('o') } |
        ConvertTo-Json | Set-Content -LiteralPath $resultPath -Encoding UTF8
} catch {
    @{ success = $false; error = $_.Exception.Message; timestamp = (Get-Date).ToString('o') } |
        ConvertTo-Json | Set-Content -LiteralPath $resultPath -Encoding UTF8
    exit 1
}
