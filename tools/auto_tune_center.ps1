param(
    [string]$Port = "",
    [int]$Baud = 115200,
    [int]$TrialMs = 30000,
    [int]$SampleMs = 100,
    [int]$TimeoutMs = 400,
    [int]$StartAbsMm = 50,
    [int]$WaitStartMs = 15000,
    [int]$SettleIgnoreMs = 2500,
    [double]$ExciteThetaDeg = 0.8,
    [int]$ExcitePulseMs = 700,
    [int]$ExciteMaxMs = 12000,
    [int]$StallErrMm = 10,
    [int]$StallWindowMs = 6000,
    [double]$StallChangeMm = 3.0,
    [int]$StallMinElapsedMs = 8000,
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
    if ($ports.Count -eq 0) { Write-Host "No COM ports found." } else {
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
    $data["err"] = 0.0 - [double]$data["x"]
    $data["abs_err"] = [math]::Abs([double]$data["err"])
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

function Set-CenterMode {
    param([System.IO.Ports.SerialPort]$Serial)
    Write-Host (Send-ExpectOk -Serial $Serial -Command "mode 0")
}

function Read-StatusOnce {
    param([System.IO.Ports.SerialPort]$Serial)
    $reply = Send-Cmd -Serial $Serial -Command "status"
    return Parse-Status -Line $reply
}

function Set-OpenLoopPulse {
    param(
        [System.IO.Ports.SerialPort]$Serial,
        [double]$ThetaDeg
    )
    Write-Host (Send-ExpectOk -Serial $Serial -Command ("set req3.first_theta {0}" -f $ThetaDeg.ToString("0.###", $Culture)))
    Write-Host (Send-ExpectOk -Serial $Serial -Command ("set req3.first_hold {0}" -f $ExcitePulseMs))
    Write-Host (Send-ExpectOk -Serial $Serial -Command ("set req3.second_theta {0}" -f $ThetaDeg.ToString("0.###", $Culture)))
    Write-Host (Send-ExpectOk -Serial $Serial -Command ("set req3.second_hold {0}" -f $ExcitePulseMs))
    Write-Host (Send-ExpectOk -Serial $Serial -Command "set req3.final_theta 0.0")
    Write-Host (Send-ExpectOk -Serial $Serial -Command "set req3.start 1")
}

function Stop-OpenLoopPulse {
    param([System.IO.Ports.SerialPort]$Serial)
    try { [void](Send-ExpectOk -Serial $Serial -Command "set req3.start 0") } catch {}
    try { [void](Send-ExpectOk -Serial $Serial -Command "set beam.theta_cmd 0.0") } catch {}
}

function Auto-ExciteToDeviation {
    param(
        [System.IO.Ports.SerialPort]$Serial,
        [string]$Name,
        [int]$Trial
    )
    Write-Host ("Auto excite: applying +/-{0:F2} deg until |x| >= {1} mm..." -f $ExciteThetaDeg, $StartAbsMm)
    Set-CenterMode -Serial $Serial
    Write-Host (Send-ExpectOk -Serial $Serial -Command "run 1")
    Start-Sleep -Milliseconds 150

    $sign = 1.0
    $bestAbs = -1.0
    $lastAbsBeforePulse = -1.0
    $start = [Environment]::TickCount
    while (([Environment]::TickCount - $start) -lt $ExciteMaxMs) {
        $status = Read-StatusOnce -Serial $Serial
        if ($null -ne $status) {
            $absX = [math]::Abs([double]$status["x"])
            if ($absX -gt $bestAbs) { $bestAbs = $absX }
            Write-Host ("excite {0,5}ms x={1,7:F1} |x|={2,6:F1} theta={3,5:F2}" -f ([Environment]::TickCount - $start), $status.x, $absX, ($sign * $ExciteThetaDeg))
            if ($absX -ge $StartAbsMm) {
                Stop-OpenLoopPulse -Serial $Serial
                Write-Host ("Start deviation reached: x={0:F1} mm" -f $status.x)
                return $true
            }
            $lastAbsBeforePulse = $absX
        }

        Set-OpenLoopPulse -Serial $Serial -ThetaDeg ($sign * $ExciteThetaDeg)
        $pulseStart = [Environment]::TickCount
        $pulseDuration = (2 * $ExcitePulseMs) + 150
        $pulseBest = $lastAbsBeforePulse
        while (([Environment]::TickCount - $pulseStart) -lt $pulseDuration) {
            Start-Sleep -Milliseconds $SampleMs
            $status = Read-StatusOnce -Serial $Serial
            if ($null -eq $status) { continue }
            $absX = [math]::Abs([double]$status["x"])
            if ($absX -gt $pulseBest) { $pulseBest = $absX }
            if ($absX -gt $bestAbs) { $bestAbs = $absX }
            Write-Host ("excite {0,5}ms x={1,7:F1} |x|={2,6:F1} theta={3,5:F2}" -f ([Environment]::TickCount - $start), $status.x, $absX, ($sign * $ExciteThetaDeg))
            if ($absX -ge $StartAbsMm) {
                Stop-OpenLoopPulse -Serial $Serial
                Write-Host ("Start deviation reached: x={0:F1} mm" -f $status.x)
                return $true
            }
        }
        Stop-OpenLoopPulse -Serial $Serial

        if ($lastAbsBeforePulse -ge 0.0 -and ($pulseBest - $lastAbsBeforePulse) -lt 4.0) {
            $sign = -$sign
            Write-Host ("Excite direction changed; best |x| so far = {0:F1} mm" -f $bestAbs)
        }
    }

    Stop-OpenLoopPulse -Serial $Serial
    Write-Host ("Auto excite failed: best |x|={0:F1} mm, required {1} mm." -f $bestAbs, $StartAbsMm)
    return $false
}

function Should-StopForStall {
    param(
        $Samples,
        [int]$ElapsedMs
    )
    if ($ElapsedMs -lt $StallMinElapsedMs -or $null -eq $Samples -or $Samples.Count -lt 8) { return $false }
    $windowStart = $ElapsedMs - $StallWindowMs
    $window = New-Object System.Collections.Generic.List[hashtable]
    foreach ($s in $Samples) {
        if ($s.ContainsKey("time_ms") -and [double]$s["time_ms"] -ge $windowStart) { $window.Add($s) }
    }
    if ($window.Count -lt 6) { return $false }
    $xMin = 999999.0
    $xMax = -999999.0
    $sumAbs = 0.0
    foreach ($s in $window) {
        $x = [double]$s["x"]
        $sumAbs += [math]::Abs($x)
        if ($x -lt $xMin) { $xMin = $x }
        if ($x -gt $xMax) { $xMax = $x }
    }
    $avgAbs = $sumAbs / [double]$window.Count
    $range = $xMax - $xMin
    return ($avgAbs -gt $StallErrMm -and $range -lt $StallChangeMm)
}

function Collect-Status {
    param(
        [System.IO.Ports.SerialPort]$Serial,
        [int]$DurationMs,
        [string]$Name,
        [int]$Trial,
        [switch]$AbortOnStall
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
            $status["time_ms"] = $elapsed
            $samples.Add($status)
            Append-StatusLog -Path $script:LogPath -Trial $Trial -Name $Name -TimeMs $elapsed -Status $status
            Write-Host ("{0,5}ms x={1,7:F1} target=0.0 err={2,7:F1} valid={3} theta={4,6:F3} total={5,6:F3} rpm={6,7:F2}" -f `
                $elapsed, $status.x, $status.err, $status.valid, $status.theta, $status.total, $status.rpm)
            if ($AbortOnStall -and (Should-StopForStall -Samples $samples -ElapsedMs $elapsed)) {
                Write-Host ("Stall detected: |err| > {0} mm and x range < {1:F1} mm for {2} ms. Skipping to next params." -f $StallErrMm, $StallChangeMm, $StallWindowMs)
                break
            }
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
        Write-Host "No valid 'ok status ...' replies were received."
    } else {
        Write-Host ("Collected {0} status samples, {1} no-reply polls, {2} non-status replies." -f $samples.Count, $noReplyCount, $badReplyCount)
    }
    return ,$samples
}

function Wait-StartDeviation {
    param(
        [System.IO.Ports.SerialPort]$Serial,
        [string]$Name,
        [int]$Trial
    )
    Write-Host ("Move/push the ball away from 0 mm now. Waiting for |x| >= {0} mm..." -f $StartAbsMm)
    $start = [Environment]::TickCount
    $lastPrint = -1000
    while (([Environment]::TickCount - $start) -lt $WaitStartMs) {
        $reply = Send-Cmd -Serial $Serial -Command "status"
        $status = Parse-Status -Line $reply
        $elapsed = [Environment]::TickCount - $start
        if ($null -ne $status) {
            $absX = [math]::Abs([double]$status["x"])
            if (($elapsed - $lastPrint) -ge 1000) {
                Write-Host ("waiting {0,5}ms x={1,7:F1} |x|={2,6:F1}" -f $elapsed, $status.x, $absX)
                $lastPrint = $elapsed
            }
            if ($absX -ge $StartAbsMm) {
                Write-Host ("Start detected: x={0:F1} mm" -f $status.x)
                return $true
            }
        }
        Start-Sleep -Milliseconds $SampleMs
    }
    Write-Host "Start deviation not detected; skipping this trial."
    return $false
}

function Score-CenterSamples {
    param($Samples)
    if ($null -eq $Samples -or $Samples.Count -lt 10) {
        return [pscustomobject]@{ Score=999999.0; StartErr=999.0; AvgErr=999.0; FinalErr=999.0; LastRange=999.0; TimeTo10=$TrialMs; ValidRatio=0.0 }
    }

    $valid = New-Object System.Collections.Generic.List[hashtable]
    foreach ($s in $Samples) {
        if ($s.ContainsKey("valid") -and [double]$s["valid"] -ge 0.5) { $valid.Add($s) }
    }
    $validRatio = $valid.Count / [double]$Samples.Count
    if ($valid.Count -lt 10) {
        return [pscustomobject]@{ Score=999999.0; StartErr=999.0; AvgErr=999.0; FinalErr=999.0; LastRange=999.0; TimeTo10=$TrialMs; ValidRatio=$validRatio }
    }

    $startWindow = [math]::Min(5, $valid.Count)
    $sumStart = 0.0
    for ($i = 0; $i -lt $startWindow; ++$i) { $sumStart += [math]::Abs([double]$valid[$i]["x"]) }
    $startErr = $sumStart / [double]$startWindow

    $scored = New-Object System.Collections.Generic.List[hashtable]
    foreach ($s in $valid) {
        if ($s.ContainsKey("time_ms") -and [double]$s["time_ms"] -lt $SettleIgnoreMs) { continue }
        $scored.Add($s)
    }
    if ($scored.Count -lt 10) { $scored = $valid }

    $sumErr = 0.0
    foreach ($s in $scored) { $sumErr += [math]::Abs([double]$s["x"]) }
    $avgErr = $sumErr / [double]$scored.Count

    $lastCount = [math]::Min([math]::Max(10, [int]($valid.Count * 0.20)), $valid.Count)
    $sumFinal = 0.0
    $lastMin = 999999.0
    $lastMax = -999999.0
    for ($i = $valid.Count - $lastCount; $i -lt $valid.Count; ++$i) {
        $x = [double]$valid[$i]["x"]
        $sumFinal += [math]::Abs($x)
        if ($x -lt $lastMin) { $lastMin = $x }
        if ($x -gt $lastMax) { $lastMax = $x }
    }
    $finalErr = $sumFinal / [double]$lastCount
    $lastRange = $lastMax - $lastMin
    $timeTo10 = $TrialMs
    foreach ($s in $valid) {
        if ($s.ContainsKey("time_ms") -and [math]::Abs([double]$s["x"]) -le 10.0) {
            $timeTo10 = [double]$s["time_ms"]
            break
        }
    }
    $notReachedPenalty = if ($timeTo10 -ge $TrialMs) { 120.0 } else { 0.0 }
    $startPenalty = if ($startErr -lt $StartAbsMm) { ($StartAbsMm - $startErr) * 20.0 } else { 0.0 }
    $invalidPenalty = (1.0 - $validRatio) * 150.0
    $score = 2.0 * $finalErr + 0.5 * $avgErr + 1.5 * $lastRange + 0.010 * $timeTo10 + $notReachedPenalty + $startPenalty + $invalidPenalty

    return [pscustomobject]@{
        Score=$score
        StartErr=$startErr
        AvgErr=$avgErr
        FinalErr=$finalErr
        LastRange=$lastRange
        TimeTo10=$timeTo10
        ValidRatio=$validRatio
    }
}

if ($ListPorts -or [string]::IsNullOrWhiteSpace($Port)) {
    Show-Ports
    if ([string]::IsNullOrWhiteSpace($Port)) {
        Write-Host ""
        Write-Host "Usage:"
        Write-Host "  .\tools\auto_tune_center.ps1 -Port COM6 -Monitor"
        Write-Host "  .\tools\auto_tune_center.ps1 -Port COM6 -Arm"
        Write-Host "  .\tools\auto_tune_center.ps1 -Port COM6 -Arm -TrialMs 30000 -StartAbsMm 50"
        exit 0
    }
}

if ([string]::IsNullOrWhiteSpace($LogPath)) {
    $stamp = Get-Date -Format "yyyyMMdd_HHmmss"
    $LogPath = Join-Path (Join-Path $PSScriptRoot "logs") ("auto_tune_center_$stamp.csv")
}

$serial = $null
try {
    $serial = New-Serial -Name $Port
    Write-Host "Connected: $Port @ $Baud"
    Write-LogHeader -Path $LogPath
    Write-Host "Log: $LogPath"

    if ($Monitor) {
        Write-Host "Center monitor mode. Target is 0 mm. Press Ctrl+C to stop."
        [void](Send-Cmd -Serial $serial -Command "run 0")
        Set-CenterMode -Serial $serial
        [void](Collect-Status -Serial $serial -DurationMs $TrialMs -Name "monitor" -Trial 0)
        exit 0
    }

    if (-not $Arm) {
        Write-Host "Center auto tuning is armed only with -Arm."
        Write-Host "Run: .\tools\auto_tune_center.ps1 -Port $Port -Arm"
        exit 0
    }

    $candidates = @(
        @{ name="fixed_param"; kp="0.018"; kd="0.020"; theta="2.60"; vel="0.12"; rate="190"; rpm="320" }
    )

    $results = New-Object System.Collections.Generic.List[object]

    Write-Host "Preflight: center mode, target fixed at 0 mm."
    [void](Send-Cmd -Serial $serial -Command "run 0")
    Write-Host (Send-Cmd -Serial $serial -Command "preset safe")
    Set-CenterMode -Serial $serial
    Write-Host (Send-Cmd -Serial $serial -Command "run 1")
    $preflight = Collect-Status -Serial $serial -DurationMs 1800 -Name "preflight" -Trial 0
    Write-Host (Send-Cmd -Serial $serial -Command "run 0")
    $preScore = Score-CenterSamples -Samples $preflight
    if ($preScore.ValidRatio -lt 0.5) {
        throw ("Preflight failed: valid ratio is only {0:P0}. Check vision before tuning." -f $preScore.ValidRatio)
    }

    for ($i = 0; $i -lt $candidates.Count; ++$i) {
        $c = $candidates[$i]
        Write-Host ""
        Write-Host ("Trial {0}/{1}: {2}" -f ($i + 1), $candidates.Count, $c.name)
        [void](Send-Cmd -Serial $serial -Command "run 0")
        Set-CenterMode -Serial $serial
        $trialValues = [pscustomobject]@{ Kp=$c.kp; Kd=$c.kd; ThetaLimit=$c.theta; VelAlpha=$c.vel; Rate=$c.rate; Rpm=$c.rpm }
        Apply-TuneValues -Serial $serial -Values $trialValues

        if (-not (Auto-ExciteToDeviation -Serial $serial -Name $c.name -Trial ($i + 1))) {
            $results.Add([pscustomobject]@{ Name=$c.name; Kp=$c.kp; Kd=$c.kd; ThetaLimit=$c.theta; VelAlpha=$c.vel; Rate=$c.rate; Rpm=$c.rpm; Score=999999.0; StartErr=0.0; AvgErr=999.0; FinalErr=999.0; LastRange=999.0; TimeTo10=$TrialMs; ValidRatio=0.0 })
            continue
        }

        Write-Host (Send-Cmd -Serial $serial -Command "run 1")
        $samples = Collect-Status -Serial $serial -DurationMs $TrialMs -Name $c.name -Trial ($i + 1) -AbortOnStall
        Write-Host (Send-Cmd -Serial $serial -Command "run 0")
        Start-Sleep -Milliseconds 800

        $score = Score-CenterSamples -Samples $samples
        $row = [pscustomobject]@{
            Name=$c.name
            Kp=$c.kp
            Kd=$c.kd
            ThetaLimit=$c.theta
            VelAlpha=$c.vel
            Rate=$c.rate
            Rpm=$c.rpm
            Score=$score.Score
            StartErr=$score.StartErr
            AvgErr=$score.AvgErr
            FinalErr=$score.FinalErr
            LastRange=$score.LastRange
            TimeTo10=$score.TimeTo10
            ValidRatio=$score.ValidRatio
        }
        $results.Add($row)
        Write-Host ("Score={0:F2}, t10={1:F0}ms, start={2:F1}, avg={3:F1}, final={4:F1}, last_range={5:F1}, valid={6:P0}" -f `
            $row.Score, $row.TimeTo10, $row.StartErr, $row.AvgErr, $row.FinalErr, $row.LastRange, $row.ValidRatio)
    }

    Write-Host ""
    Write-Host "Results:"
    $results | Sort-Object Score | Format-Table -AutoSize

    $best = $results | Sort-Object Score | Select-Object -First 1
    if ($best.Score -ge 999000.0) {
        throw "No usable trial was scored. Make sure you push the ball at least StartAbsMm away for each trial."
    }

    Write-Host ""
    Write-Host ("Best: {0}" -f $best.Name)
    Write-Host "Applying best center-hold params:"
    Apply-TuneValues -Serial $serial -Values $best
    Write-Host "Center tuning finished. Target remains 0 mm; verify by pushing the ball away and watching it return."
} finally {
    if ($null -ne $serial) {
        if ($serial.IsOpen) {
            try { [void](Send-Cmd -Serial $serial -Command "run 0") } catch {}
            $serial.Close()
        }
        $serial.Dispose()
    }
}
