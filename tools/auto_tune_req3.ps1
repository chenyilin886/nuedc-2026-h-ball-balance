param(
    [string]$Port = "",
    [int]$Baud = 115200,
    [int]$TrialMs = 6500,
    [int]$SampleMs = 80,
    [int]$TimeoutMs = 400,
    [switch]$Monitor,
    [switch]$Arm,
    [switch]$ListPorts,
    [string]$LogPath = ""
)

Set-StrictMode -Version 3.0
$ErrorActionPreference = "Stop"
$Culture = [System.Globalization.CultureInfo]::InvariantCulture

function Show-Ports {
    $ports = @([System.IO.Ports.SerialPort]::GetPortNames() | Sort-Object)
    if ($ports.Count -eq 0) {
        Write-Host "No COM ports found."
    } else {
        Write-Host "COM ports:"
        foreach ($p in $ports) { Write-Host "  $p" }
    }
}

function New-Serial {
    param([string]$Name)
    $serial = [System.IO.Ports.SerialPort]::new($Name, $Baud, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
    $serial.ReadTimeout = $TimeoutMs
    $serial.WriteTimeout = $TimeoutMs
    $serial.NewLine = "`n"
    $serial.Open()
    Start-Sleep -Milliseconds 150
    [void]$serial.ReadExisting()
    return $serial
}

function Read-Reply {
    param([System.IO.Ports.SerialPort]$Serial)
    $deadline = [Environment]::TickCount + $TimeoutMs
    $reply = ""

    while ([Environment]::TickCount -lt $deadline) {
        $chunk = $Serial.ReadExisting()
        if (-not [string]::IsNullOrEmpty($chunk)) {
            $reply += $chunk
            if ($reply -match "(`r|`n)$") { break }
        } else {
            Start-Sleep -Milliseconds 15
        }
    }
    return $reply.Trim()
}

function Send-Cmd {
    param(
        [System.IO.Ports.SerialPort]$Serial,
        [string]$Command
    )
    [void]$Serial.ReadExisting()
    $Serial.Write($Command + "`r`n")
    return Read-Reply -Serial $Serial
}

function Send-ExpectOk {
    param(
        [System.IO.Ports.SerialPort]$Serial,
        [string]$Command
    )
    $reply = Send-Cmd -Serial $Serial -Command $Command
    if ($reply -notmatch "ok") {
        throw ("Command failed: {0} -> {1}" -f $Command, $reply)
    }
    return $reply
}

function Apply-TuneValues {
    param(
        [System.IO.Ports.SerialPort]$Serial,
        $Values
    )
    $commands = @(
        ("set ball.kp {0}" -f $Values.Kp),
        ("set ball.kd {0}" -f $Values.Kd),
        ("set ball.theta_limit {0}" -f $Values.ThetaLimit),
        ("set ball.vel_alpha {0}" -f $Values.VelAlpha),
        ("set beam.rate {0}" -f $Values.Rate),
        ("set beam.rpm_limit {0}" -f $Values.Rpm)
    )
    foreach ($cmd in $commands) {
        Write-Host (Send-ExpectOk -Serial $Serial -Command $cmd)
    }
}

function Parse-Status {
    param([string]$Line)

    if ([string]::IsNullOrWhiteSpace($Line)) { return $null }

    $idx = $Line.IndexOf("ok status ")
    if ($idx -lt 0) { return $null }
    if ($idx -gt 0) { $Line = $Line.Substring($idx) }

    $data = @{}
    foreach ($match in [regex]::Matches($Line, "([A-Za-z_]+)=(-?[0-9]+(?:\.[0-9]+)?)")) {
        $data[$match.Groups[1].Value] = [double]::Parse($match.Groups[2].Value, $Culture)
    }

    if (-not $data.ContainsKey("x") -or -not $data.ContainsKey("target")) { return $null }

    $data["err"] = $data["target"] - $data["x"]
    $data["abs_err"] = [math]::Abs($data["err"])
    return $data
}

function Write-LogHeader {
    param([string]$Path)
    if ([string]::IsNullOrWhiteSpace($Path)) { return }
    $dir = Split-Path -Parent $Path
    if (-not [string]::IsNullOrWhiteSpace($dir) -and -not (Test-Path -LiteralPath $dir)) {
        New-Item -ItemType Directory -Path $dir | Out-Null
    }
    "trial,name,time_ms,run,mode,valid,step,done,arr,x,target,err,vel,kp,kd,theta,total,rpm" | Set-Content -LiteralPath $Path -Encoding UTF8
}

function Append-StatusLog {
    param(
        [string]$Path,
        [int]$Trial,
        [string]$Name,
        [int]$TimeMs,
        [hashtable]$Status
    )
    if ([string]::IsNullOrWhiteSpace($Path)) { return }
    $keys = @("run","mode","valid","step","done","arr","x","target","err","vel","kp","kd","theta","total","rpm")
    $values = foreach ($key in $keys) {
        if ($Status.ContainsKey($key)) { $Status[$key].ToString("G9", $Culture) } else { "" }
    }
    ("{0},{1},{2},{3}" -f $Trial, $Name, $TimeMs, ($values -join ",")) | Add-Content -LiteralPath $Path -Encoding UTF8
}

function Get-SampleCount {
    param($Samples)
    if ($null -eq $Samples) { return 0 }
    return [int]$Samples.Count
}

function Collect-Status {
    param(
        [System.IO.Ports.SerialPort]$Serial,
        [int]$DurationMs,
        [string]$Name,
        [int]$Trial
    )

    $samples = New-Object System.Collections.Generic.List[hashtable]
    $start = [Environment]::TickCount
    $noReplyCount = 0
    $badReplyCount = 0
    $nextNoticeMs = 1000

    while (([Environment]::TickCount - $start) -lt $DurationMs) {
        $reply = Send-Cmd -Serial $Serial -Command "status"
        $status = Parse-Status -Line $reply
        $elapsed = [Environment]::TickCount - $start
        if ($null -ne $status) {
            $samples.Add($status)
            Append-StatusLog -Path $script:LogPath -Trial $Trial -Name $Name -TimeMs $elapsed -Status $status
            Write-Host ("{0,5}ms x={1,7:F1} target={2,7:F1} err={3,7:F1} valid={4} step={5} done={6} theta={7,6:F3} total={8,6:F3} rpm={9,7:F2}" -f `
                $elapsed, $status.x, $status.target, $status.err, $status.valid, $status.step, $status.done, $status.theta, $status.total, $status.rpm)
        } elseif ([string]::IsNullOrWhiteSpace($reply)) {
            ++$noReplyCount
            if ($elapsed -ge $nextNoticeMs) {
                Write-Host ("{0,5}ms [no reply] UART7 has no response to 'status'" -f $elapsed)
                $nextNoticeMs += 1000
            }
        } else {
            ++$badReplyCount
            Write-Host ("{0,5}ms [raw] {1}" -f $elapsed, $reply)
        }
        Start-Sleep -Milliseconds $SampleMs
    }

    if ($samples.Count -eq 0) {
        Write-Host ""
        Write-Host "No valid 'ok status ...' replies were received."
        Write-Host "Check: latest firmware downloaded, board running, UART7 PE8->USB RX, PE7<-USB TX, GND common, 115200 8N1, correct COM port."
        Write-Host "Quick manual test: powershell -ExecutionPolicy Bypass -File `"$PSScriptRoot\uart7_tune.ps1`" -Port $($Serial.PortName) -Command `"status`""
    } else {
        Write-Host ("Collected {0} valid status samples, {1} no-reply polls, {2} non-status replies." -f $samples.Count, $noReplyCount, $badReplyCount)
    }

    return ,$samples
}

function Score-Samples {
    param($Samples)

    $sampleCount = Get-SampleCount -Samples $Samples
    if ($sampleCount -lt 8) {
        return [pscustomobject]@{ Score = 999999.0; AvgErr = 999.0; FinalErr = 999.0; Overshoot = 999.0; ValidRatio = 0.0; Done = 0.0 }
    }

    $valid = New-Object System.Collections.Generic.List[hashtable]
    foreach ($s in $Samples) {
        if ($s.ContainsKey("valid") -and [double]$s["valid"] -ge 0.5) {
            $valid.Add($s)
        }
    }

    $validRatio = $valid.Count / [double]$sampleCount
    if ($valid.Count -lt 5) {
        return [pscustomobject]@{ Score = 999999.0; AvgErr = 999.0; FinalErr = 999.0; Overshoot = 999.0; ValidRatio = $validRatio; Done = 0.0 }
    }

    $sumErr = 0.0
    foreach ($s in $valid) { $sumErr += [double]$s["abs_err"] }
    $avgErr = $sumErr / [double]$valid.Count

    $lastCount = [math]::Min(12, $valid.Count)
    $sumFinalErr = 0.0
    for ($i = $valid.Count - $lastCount; $i -lt $valid.Count; ++$i) {
        $sumFinalErr += [double]$valid[$i]["abs_err"]
    }
    $finalErr = $sumFinalErr / [double]$lastCount

    $maxOvershoot = 0.0
    $xMin = 999999.0
    $xMax = -999999.0
    foreach ($s in $valid) {
        $x = [double]$s["x"]
        if ($x -lt $xMin) { $xMin = $x }
        if ($x -gt $xMax) { $xMax = $x }
        if ([math]::Abs([double]$s["target"]) -ge 30.0) {
            $over = [math]::Abs($x) - [math]::Abs([double]$s["target"])
            if ($over -gt $maxOvershoot) { $maxOvershoot = $over }
        }
    }
    $movement = $xMax - $xMin

    $done = 0.0
    foreach ($s in $valid) {
        if ($s.ContainsKey("done") -and [double]$s["done"] -ge 0.5) {
            $done = 1.0
            break
        }
    }

    $invalidPenalty = (1.0 - $validRatio) * 120.0
    $doneBonus = if ($done -gt 0.5) { -35.0 } else { 25.0 }
    $movementPenalty = if ($movement -lt 8.0) { (8.0 - $movement) * 25.0 } else { 0.0 }
    $score = $avgErr + 1.7 * $finalErr + 3.0 * $maxOvershoot + $invalidPenalty + $doneBonus + $movementPenalty

    return [pscustomobject]@{
        Score = $score
        AvgErr = $avgErr
        FinalErr = $finalErr
        Overshoot = $maxOvershoot
        Movement = $movement
        ValidRatio = $validRatio
        Done = $done
    }
}

if ($ListPorts -or [string]::IsNullOrWhiteSpace($Port)) {
    Show-Ports
    if ([string]::IsNullOrWhiteSpace($Port)) {
        Write-Host ""
        Write-Host "Usage:"
        Write-Host "  .\tools\auto_tune_req3.ps1 -Port COM6 -Monitor"
        Write-Host "  .\tools\auto_tune_req3.ps1 -Port COM6 -Arm"
        exit 0
    }
}

if ([string]::IsNullOrWhiteSpace($LogPath)) {
    $stamp = Get-Date -Format "yyyyMMdd_HHmmss"
    $LogPath = Join-Path (Join-Path $PSScriptRoot "logs") ("auto_tune_req3_$stamp.csv")
}

$serial = $null
try {
    $serial = New-Serial -Name $Port
    Write-Host "Connected: $Port @ $Baud"
    Write-LogHeader -Path $LogPath
    Write-Host "Log: $LogPath"

    if ($Monitor) {
        Write-Host "Monitor mode. Press Ctrl+C to stop."
        [void](Collect-Status -Serial $serial -DurationMs $TrialMs -Name "monitor" -Trial 0)
        exit 0
    }

    if (-not $Arm) {
        Write-Host "Auto tuning is armed only with -Arm."
        Write-Host "First run monitor mode and confirm status is valid:"
        Write-Host "  .\tools\auto_tune_req3.ps1 -Port $Port -Monitor"
        exit 0
    }

    $candidates = @(
        @{ name = "move_a"; kp = "0.018"; kd = "0.0030"; theta = "2.00"; rate = "140"; rpm = "260"; vel = "0.12" },
        @{ name = "move_b"; kp = "0.022"; kd = "0.0040"; theta = "2.40"; rate = "170"; rpm = "300"; vel = "0.12" },
        @{ name = "move_c"; kp = "0.026"; kd = "0.0050"; theta = "2.80"; rate = "200"; rpm = "340"; vel = "0.11" },
        @{ name = "move_d"; kp = "0.030"; kd = "0.0060"; theta = "3.20"; rate = "230"; rpm = "380"; vel = "0.10" },
        @{ name = "move_e"; kp = "0.034"; kd = "0.0070"; theta = "3.60"; rate = "260"; rpm = "420"; vel = "0.10" }
    )

    $results = New-Object System.Collections.Generic.List[object]

    Write-Host "Preflight: enabling mode 1 / req3 and checking valid feedback..."
    [void](Send-Cmd -Serial $serial -Command "run 0")
    Start-Sleep -Milliseconds 250
    Write-Host (Send-Cmd -Serial $serial -Command "preset safe")
    Write-Host (Send-Cmd -Serial $serial -Command "preset req3")
    Write-Host (Send-Cmd -Serial $serial -Command "mode 1")
    Start-Sleep -Milliseconds 200
    Write-Host (Send-Cmd -Serial $serial -Command "run 1")
    $preflight = Collect-Status -Serial $serial -DurationMs ([math]::Max(1800, $SampleMs * 12)) -Name "preflight" -Trial 0
    $preScore = Score-Samples -Samples $preflight
    Write-Host (Send-Cmd -Serial $serial -Command "run 0")

    if ((Get-SampleCount -Samples $preflight) -lt 8) {
        throw "Preflight failed: UART7 did not return enough status samples. Reset the board and rerun -Arm on the correct COM port."
    }
    if ($preScore.ValidRatio -lt 0.5) {
        throw ("Preflight failed: vision/control valid ratio is only {0:P0}. Auto tuning needs stable valid=1 feedback first." -f $preScore.ValidRatio)
    }
    Write-Host ("Preflight OK: valid={0:P0}, avg_err={1:F1}, final_err={2:F1}" -f $preScore.ValidRatio, $preScore.AvgErr, $preScore.FinalErr)
    Start-Sleep -Milliseconds 400

    for ($i = 0; $i -lt $candidates.Count; ++$i) {
        $c = $candidates[$i]
        Write-Host ""
        Write-Host ("Trial {0}/{1}: {2}" -f ($i + 1), $candidates.Count, $c.name)

        [void](Send-Cmd -Serial $serial -Command "run 0")
        Start-Sleep -Milliseconds 250
        $trialValues = [pscustomobject]@{ Kp = $c.kp; Kd = $c.kd; ThetaLimit = $c.theta; VelAlpha = $c.vel; Rate = $c.rate; Rpm = $c.rpm }
        Apply-TuneValues -Serial $serial -Values $trialValues
        Write-Host (Send-Cmd -Serial $serial -Command "preset req3")
        Write-Host (Send-Cmd -Serial $serial -Command "mode 1")
        Start-Sleep -Milliseconds 200
        Write-Host (Send-Cmd -Serial $serial -Command "run 1")

        $samples = Collect-Status -Serial $serial -DurationMs $TrialMs -Name $c.name -Trial ($i + 1)
        Write-Host (Send-Cmd -Serial $serial -Command "run 0")
        Start-Sleep -Milliseconds 500

        $score = Score-Samples -Samples $samples
        $row = [pscustomobject]@{
            Name = $c.name
            Kp = $c.kp
            Kd = $c.kd
            ThetaLimit = $c.theta
            VelAlpha = $c.vel
            Rate = $c.rate
            Rpm = $c.rpm
            Score = $score.Score
            AvgErr = $score.AvgErr
            FinalErr = $score.FinalErr
            Overshoot = $score.Overshoot
            Movement = $score.Movement
            ValidRatio = $score.ValidRatio
            Done = $score.Done
        }
        $results.Add($row)
        Write-Host ("Score={0:F2}, avg_err={1:F1}, final_err={2:F1}, overshoot={3:F1}, move={4:F1}, valid={5:P0}, done={6}" -f `
            $row.Score, $row.AvgErr, $row.FinalErr, $row.Overshoot, $row.Movement, $row.ValidRatio, $row.Done)
    }

    $best = $results | Sort-Object Score | Select-Object -First 1
    Write-Host ""
    Write-Host "Results:"
    $results | Sort-Object Score | Format-Table -AutoSize

    Write-Host ""
    Write-Host ("Best: {0}" -f $best.Name)
    Write-Host "Applying best:"
    Apply-TuneValues -Serial $serial -Values $best
    Write-Host "Auto tuning finished. Keep these values only after you verify stability."
} finally {
    if ($null -ne $serial) {
        if ($serial.IsOpen) {
            try { [void](Send-Cmd -Serial $serial -Command "run 0") } catch {}
            $serial.Close()
        }
        $serial.Dispose()
    }
}
