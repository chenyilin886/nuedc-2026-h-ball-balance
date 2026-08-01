param(
    [string]$Port = "",
    [int]$Baud = 115200,
    [string]$Command = "",
    [int]$TimeoutMs = 500,
    [switch]$ListPorts
)

Set-StrictMode -Version 3.0
$ErrorActionPreference = "Stop"

function Show-Ports {
    $ports = @([System.IO.Ports.SerialPort]::GetPortNames() | Sort-Object)
    if ($ports.Count -eq 0) {
        Write-Host "No COM ports found."
    } else {
        Write-Host "COM ports:"
        foreach ($p in $ports) {
            Write-Host "  $p"
        }
    }
}

function Read-Reply {
    param([System.IO.Ports.SerialPort]$Serial)

    Start-Sleep -Milliseconds 80
    $deadline = [Environment]::TickCount + $TimeoutMs
    $reply = ""

    while ([Environment]::TickCount -lt $deadline) {
        $chunk = $Serial.ReadExisting()
        if (-not [string]::IsNullOrEmpty($chunk)) {
            $reply += $chunk
            if ($reply -match "(\r|\n)$") {
                break
            }
        } else {
            Start-Sleep -Milliseconds 20
        }
    }

    return $reply.Trim()
}

if ($ListPorts -or [string]::IsNullOrWhiteSpace($Port)) {
    Show-Ports
    if ([string]::IsNullOrWhiteSpace($Port)) {
        Write-Host ""
        Write-Host "Usage:"
        Write-Host "  .\tools\uart7_tune.ps1 -Port COM8 -Command `"set ball.kp 0.012`""
        Write-Host "  .\tools\uart7_tune.ps1 -Port COM8"
        exit 0
    }
}

$serial = [System.IO.Ports.SerialPort]::new($Port, $Baud, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$serial.ReadTimeout = $TimeoutMs
$serial.WriteTimeout = $TimeoutMs
$serial.NewLine = "`n"

try {
    $serial.Open()
    Write-Host "UART7 tune connected: $Port @ $Baud"

    if (-not [string]::IsNullOrWhiteSpace($Command)) {
        $serial.Write($Command + "`r`n")
        $reply = Read-Reply -Serial $serial
        if ($reply.Length -gt 0) {
            Write-Host $reply
        } else {
            Write-Host "[no reply]"
        }
        exit 0
    }

    Write-Host "Type commands such as: status, preset faster, set ball.kp 0.012"
    Write-Host "Type quit to exit."
    while ($true) {
        $line = Read-Host "uart7"
        if ($line -eq "quit" -or $line -eq "exit") {
            break
        }
        if ([string]::IsNullOrWhiteSpace($line)) {
            continue
        }
        $serial.Write($line + "`r`n")
        $reply = Read-Reply -Serial $serial
        if ($reply.Length -gt 0) {
            Write-Host $reply
        } else {
            Write-Host "[no reply]"
        }
    }
} finally {
    if ($serial.IsOpen) {
        $serial.Close()
    }
    $serial.Dispose()
}


