param([switch]$Restore)
$ErrorActionPreference = 'Stop'
$taskRoot = $PSScriptRoot
$admin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
if (-not $admin) {
    $taskArgs = '-NoProfile -ExecutionPolicy Bypass -File "' + $PSCommandPath + '"'
    if ($Restore) { $taskArgs += ' -Restore' }
    try { Start-Process -FilePath 'powershell.exe' -Verb RunAs -ArgumentList $taskArgs -Wait }
    catch { Write-Host ('未取得管理员权限：' + $_.Exception.Message); Read-Host '按回车关闭' }
    exit
}
try {
    $adapter = @(Get-NetAdapter | Where-Object { $_.MacAddress -eq '1C-61-B4-46-C9-9B' -and $_.InterfaceDescription -eq 'TP-LINK 100Mbps Ethernet USB Adapter' })
    if ($adapter.Count -ne 1) { throw '找不到已核对的 TP-LINK USB 网口，未修改网络。' }
    $idx = $adapter[0].ifIndex
    $backupPath = Join-Path $taskRoot '网口原始配置.json'
    if ($Restore) {
        if (-not (Test-Path -LiteralPath $backupPath)) { throw '没有原始配置记录，未修改网络。' }
        $backup = Get-Content -LiteralPath $backupPath -Raw | ConvertFrom-Json
        if ($backup.MacAddress -ne $adapter[0].MacAddress) { throw '原始配置记录与当前网口不一致。' }
        Get-NetIPAddress -InterfaceIndex $idx -AddressFamily IPv4 -ErrorAction SilentlyContinue | Where-Object IPAddress -eq '192.168.1.102' | Remove-NetIPAddress -Confirm:$false
        if ($backup.Dhcp -eq 'Enabled') { Set-NetIPInterface -InterfaceIndex $idx -AddressFamily IPv4 -Dhcp Enabled }
        Write-Host '已移除本工具设置的地址，并恢复原来的 DHCP 设置。'
    } else {
        if ($adapter[0].Status -ne 'Up') { throw 'USB 网口未连接，请检查网线。' }
        $ipv4 = @(Get-NetIPAddress -InterfaceIndex $idx -AddressFamily IPv4)
        $otherStatic = @($ipv4 | Where-Object { $_.IPAddress -notlike '169.254.*' -and $_.IPAddress -ne '192.168.1.102' })
        if ($otherStatic.Count -gt 0) { throw '该网口已有其他 IPv4 地址，为避免覆盖，未修改。请把窗口内容发给助手。' }
        if (-not (Test-Path -LiteralPath $backupPath)) {
            $original = Get-NetIPInterface -InterfaceIndex $idx -AddressFamily IPv4
            [ordered]@{MacAddress=$adapter[0].MacAddress; InterfaceAlias=$adapter[0].Name; Dhcp=[string]$original.Dhcp; IPv4=@($ipv4 | Select-Object IPAddress,PrefixLength)} | ConvertTo-Json -Depth 5 | Set-Content -LiteralPath $backupPath -Encoding UTF8
        }
        if (-not ($ipv4 | Where-Object IPAddress -eq '192.168.1.102')) {
            New-NetIPAddress -InterfaceIndex $idx -IPAddress '192.168.1.102' -PrefixLength 24 -AddressFamily IPv4 | Out-Null
        }
        Write-Host 'USB 网口已设置：192.168.1.102 / 255.255.255.0；未设置默认网关。'
        Write-Host '正在测试台式机 192.168.1.101，请稍等……'
        Start-Sleep -Seconds 3
        $pingText = & ping.exe -4 -S 192.168.1.102 -n 3 -w 1000 192.168.1.101 2>&1
        $pingText | ForEach-Object { Write-Host $_ }
        [ordered]@{Time=(Get-Date).ToString('o'); LocalIP='192.168.1.102'; DesktopIP='192.168.1.101'; Adapter=$adapter[0].Name; PingOutput=($pingText -join "`r`n"); Neighbors=@(Get-NetNeighbor -InterfaceIndex $idx -IPAddress '192.168.1.101' -ErrorAction SilentlyContinue | Select-Object IPAddress,LinkLayerAddress,State)} | ConvertTo-Json -Depth 5 | Set-Content -LiteralPath (Join-Path $taskRoot '网络配置结果.json') -Encoding UTF8
        Write-Host '测试记录已保存。请回到聊天，告诉助手“配置完成”。'
        Write-Host '若未收到 ping 回复，也请保留窗口；这可能是台式机防火墙或接线问题，需要进一步检查。'
    }
} catch {
    Write-Host ('操作未完成：' + $_.Exception.Message) -ForegroundColor Red
}
Read-Host '按回车关闭窗口'
