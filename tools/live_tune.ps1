param(
    [string]$ProjectRoot = "",
    [string]$MapPath = "",
    [string]$AxfPath = "",
    [string]$JLinkPath = "",
    [string]$FromElfPath = "C:\Keil_v5\ARM\ARMCLANG\bin\fromelf.exe",
    [string]$Device = "STM32F427II",
    [string]$Interface = "SWD",
    [int]$Speed = 4000,
    [string]$Command = "",
    [switch]$NoGo,
    [switch]$DryRun
)

Set-StrictMode -Version 3.0
$ErrorActionPreference = "Stop"
$Culture = [System.Globalization.CultureInfo]::InvariantCulture

if ([string]::IsNullOrWhiteSpace($ProjectRoot)) {
    $ProjectRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
}

function Find-FirstExisting {
    param([string[]]$Paths)
    foreach ($path in $Paths) {
        if (-not [string]::IsNullOrWhiteSpace($path) -and (Test-Path -LiteralPath $path)) {
            return (Resolve-Path -LiteralPath $path).Path
        }
    }
    return $null
}

function Find-LatestFile {
    param(
        [string]$Root,
        [string]$Filter
    )
    $item = Get-ChildItem -LiteralPath $Root -Recurse -Filter $Filter -ErrorAction SilentlyContinue |
        Sort-Object LastWriteTime -Descending |
        Select-Object -First 1
    if ($null -eq $item) {
        return $null
    }
    return $item.FullName
}

function Resolve-Tools {
    if ([string]::IsNullOrWhiteSpace($script:JLinkPath)) {
        $script:JLinkPath = Find-FirstExisting @(
            "C:\Program Files\SEGGER\JLink_V950\JLink.exe",
            "C:\Keil_v5\ARM\Segger\JLink.exe"
        )
    }

    if ([string]::IsNullOrWhiteSpace($script:JLinkPath)) {
        throw "JLink.exe was not found. Pass -JLinkPath `"C:\path\to\JLink.exe`"."
    }

    if ([string]::IsNullOrWhiteSpace($script:AxfPath)) {
        $script:AxfPath = Find-LatestFile -Root (Join-Path $ProjectRoot "MDK-ARM") -Filter "*.axf"
    }

    if ([string]::IsNullOrWhiteSpace($script:MapPath)) {
        $preferred = Join-Path $ProjectRoot "MDK-ARM\2026OmniChassis_A_board\2026OmniChassis_A_board.map"
        if (Test-Path -LiteralPath $preferred) {
            $script:MapPath = (Resolve-Path -LiteralPath $preferred).Path
        } else {
            $script:MapPath = Find-LatestFile -Root (Join-Path $ProjectRoot "MDK-ARM") -Filter "*.map"
        }
    }
}

$WantedSymbols = @(
    "ball_param",
    "beam_param",
    "req3_open_loop",
    "vision_mode1_req3",
    "ball_state",
    "vision_mode1_req3_state"
)

function Parse-SymbolText {
    param([string]$Text)

    $symbols = @{}
    $names = ($WantedSymbols | ForEach-Object { [regex]::Escape($_) }) -join "|"
    $pattern = "^\s*(?<name>$names)\s+(?<addr>0x[0-9A-Fa-f]+)\s+(?:Data|Zero)\s+(?<size>\d+)\s+"

    foreach ($line in ($Text -split "`r?`n")) {
        if ($line -match $pattern) {
            $symbols[$Matches.name] = [pscustomobject]@{
                Name = $Matches.name
                Address = [Convert]::ToUInt32($Matches.addr.Substring(2), 16)
                Size = [int]$Matches.size
            }
        }
    }

    return $symbols
}

function Resolve-Symbols {
    Resolve-Tools

    $symbols = @{}
    if (-not [string]::IsNullOrWhiteSpace($AxfPath) -and
        (Test-Path -LiteralPath $AxfPath) -and
        (Test-Path -LiteralPath $FromElfPath)) {
        try {
            $fromElfText = (& $FromElfPath --text -s $AxfPath 2>$null) -join "`n"
            $symbols = Parse-SymbolText -Text $fromElfText
        } catch {
            $symbols = @{}
        }
    }

    $missing = @($WantedSymbols | Where-Object { -not $symbols.ContainsKey($_) })
    if ($missing.Count -gt 0) {
        if ([string]::IsNullOrWhiteSpace($MapPath) -or -not (Test-Path -LiteralPath $MapPath)) {
            throw "Map file was not found. Build the Keil project first, or pass -MapPath."
        }
        $mapText = Get-Content -LiteralPath $MapPath -Raw
        $mapSymbols = Parse-SymbolText -Text $mapText
        foreach ($name in $mapSymbols.Keys) {
            $symbols[$name] = $mapSymbols[$name]
        }
    }

    $missing = @($WantedSymbols | Where-Object { -not $symbols.ContainsKey($_) })
    if ($missing.Count -gt 0) {
        throw "Missing symbols: $($missing -join ', '). Rebuild the project and try again."
    }

    return $symbols
}

$FieldList = @(
    [pscustomobject]@{ Name = "ball.enable";       Symbol = "ball_param";         Offset = 0;  Type = "u8";    Note = "0/1, ball outer loop enable" },
    [pscustomobject]@{ Name = "ball.target";       Symbol = "ball_param";         Offset = 4;  Type = "float"; Note = "target position, mm" },
    [pscustomobject]@{ Name = "ball.kp";           Symbol = "ball_param";         Offset = 8;  Type = "float"; Note = "position P, deg/mm" },
    [pscustomobject]@{ Name = "ball.kd";           Symbol = "ball_param";         Offset = 12; Type = "float"; Note = "velocity damping, deg/(mm/s)" },
    [pscustomobject]@{ Name = "ball.theta_limit";  Symbol = "ball_param";         Offset = 16; Type = "float"; Note = "ball loop output limit, deg" },
    [pscustomobject]@{ Name = "ball.vel_alpha";    Symbol = "ball_param";         Offset = 20; Type = "float"; Note = "velocity LPF alpha, 0..1" },

    [pscustomobject]@{ Name = "beam.enable";       Symbol = "beam_param";         Offset = 0;  Type = "u8";    Note = "0/1, beam control enable" },
    [pscustomobject]@{ Name = "beam.gyro_axis";    Symbol = "beam_param";         Offset = 1;  Type = "u8";    Note = "gyro axis index, 0..2" },
    [pscustomobject]@{ Name = "beam.theta_cmd";    Symbol = "beam_param";         Offset = 4;  Type = "float"; Note = "manual beam command, deg" },
    [pscustomobject]@{ Name = "beam.bias";         Symbol = "beam_param";         Offset = 8;  Type = "float"; Note = "level zero bias, deg" },
    [pscustomobject]@{ Name = "beam.rate";         Symbol = "beam_param";         Offset = 12; Type = "float"; Note = "theta command slew rate, deg/s" },
    [pscustomobject]@{ Name = "beam.theta_limit";  Symbol = "beam_param";         Offset = 16; Type = "float"; Note = "final beam command limit, deg" },
    [pscustomobject]@{ Name = "beam.theta_sign";   Symbol = "beam_param";         Offset = 20; Type = "float"; Note = "angle feedback sign" },
    [pscustomobject]@{ Name = "beam.gyro_sign";    Symbol = "beam_param";         Offset = 24; Type = "float"; Note = "gyro feedback sign" },
    [pscustomobject]@{ Name = "beam.motor_dir";    Symbol = "beam_param";         Offset = 28; Type = "float"; Note = "motor output sign" },
    [pscustomobject]@{ Name = "beam.angle_scale";  Symbol = "beam_param";         Offset = 32; Type = "float"; Note = "angle error scale" },
    [pscustomobject]@{ Name = "beam.gyro_scale";   Symbol = "beam_param";         Offset = 36; Type = "float"; Note = "gyro scale" },
    [pscustomobject]@{ Name = "beam.angle.kp";     Symbol = "beam_param";         Offset = 40; Type = "float"; Note = "beam angle PID kp" },
    [pscustomobject]@{ Name = "beam.angle.ki";     Symbol = "beam_param";         Offset = 44; Type = "float"; Note = "beam angle PID ki" },
    [pscustomobject]@{ Name = "beam.angle.kd";     Symbol = "beam_param";         Offset = 48; Type = "float"; Note = "beam angle PID kd" },
    [pscustomobject]@{ Name = "beam.speed.kp";     Symbol = "beam_param";         Offset = 52; Type = "float"; Note = "GM2006 speed PID kp" },
    [pscustomobject]@{ Name = "beam.speed.ki";     Symbol = "beam_param";         Offset = 56; Type = "float"; Note = "GM2006 speed PID ki" },
    [pscustomobject]@{ Name = "beam.speed.kd";     Symbol = "beam_param";         Offset = 60; Type = "float"; Note = "GM2006 speed PID kd" },
    [pscustomobject]@{ Name = "beam.rpm_limit";    Symbol = "beam_param";         Offset = 64; Type = "float"; Note = "motor rpm command limit" },
    [pscustomobject]@{ Name = "beam.current_limit";Symbol = "beam_param";         Offset = 68; Type = "float"; Note = "motor current limit" },
    [pscustomobject]@{ Name = "beam.acc_ff";       Symbol = "beam_param";         Offset = 72; Type = "u8";    Note = "0/1, acceleration feedforward" },
    [pscustomobject]@{ Name = "beam.acc_axis";     Symbol = "beam_param";         Offset = 73; Type = "u8";    Note = "acc axis index, 0..2" },
    [pscustomobject]@{ Name = "beam.acc_remove_g"; Symbol = "beam_param";         Offset = 74; Type = "u8";    Note = "0/1, remove gravity component" },
    [pscustomobject]@{ Name = "beam.acc_sign";     Symbol = "beam_param";         Offset = 76; Type = "float"; Note = "acc direction sign" },
    [pscustomobject]@{ Name = "beam.acc_zero_g";   Symbol = "beam_param";         Offset = 80; Type = "float"; Note = "level/static acc zero" },
    [pscustomobject]@{ Name = "beam.acc_lpf";      Symbol = "beam_param";         Offset = 84; Type = "float"; Note = "acc LPF alpha, 0..1" },
    [pscustomobject]@{ Name = "beam.acc_ff_gain";  Symbol = "beam_param";         Offset = 88; Type = "float"; Note = "acc feedforward gain" },
    [pscustomobject]@{ Name = "beam.acc_ff_limit"; Symbol = "beam_param";         Offset = 92; Type = "float"; Note = "acc feedforward limit, deg" },

    [pscustomobject]@{ Name = "vision.enable";     Symbol = "vision_mode1_req3";  Offset = 0;  Type = "u8";    Note = "0/1, mode1 req3 enable" },
    [pscustomobject]@{ Name = "vision.cmd_mode";   Symbol = "vision_mode1_req3";  Offset = 1;  Type = "u8";    Note = "0 idle, 1 center, 2 target" },
    [pscustomobject]@{ Name = "vision.target";     Symbol = "vision_mode1_req3";  Offset = 2;  Type = "i16";   Note = "manual target, mm" },
    [pscustomobject]@{ Name = "vision.first";      Symbol = "vision_mode1_req3";  Offset = 4;  Type = "i16";   Note = "req3 first target, mm" },
    [pscustomobject]@{ Name = "vision.final";      Symbol = "vision_mode1_req3";  Offset = 6;  Type = "i16";   Note = "req3 final target, mm" },
    [pscustomobject]@{ Name = "vision.band";       Symbol = "vision_mode1_req3";  Offset = 8;  Type = "i16";   Note = "arrival band, mm" },
    [pscustomobject]@{ Name = "vision.stable_ms";  Symbol = "vision_mode1_req3";  Offset = 12; Type = "u32";   Note = "final target stable time, ms" },
    [pscustomobject]@{ Name = "vision.limit_ms";   Symbol = "vision_mode1_req3";  Offset = 16; Type = "u32";   Note = "req3 time limit, ms" },
    [pscustomobject]@{ Name = "vision.stop_lost";  Symbol = "vision_mode1_req3";  Offset = 20; Type = "u8";    Note = "lost threshold" },
    [pscustomobject]@{ Name = "vision.timeout_ms"; Symbol = "vision_mode1_req3";  Offset = 24; Type = "u32";   Note = "rx timeout, ms" },
    [pscustomobject]@{ Name = "vision.refresh_ms"; Symbol = "vision_mode1_req3";  Offset = 28; Type = "u32";   Note = "XCMD refresh interval, ms" },
    [pscustomobject]@{ Name = "vision.send_now";   Symbol = "vision_mode1_req3";  Offset = 32; Type = "u8";    Note = "write 1 to force one XCMD" },

    [pscustomobject]@{ Name = "req3.start";        Symbol = "req3_open_loop";     Offset = 0;  Type = "u8";    Note = "write 1 to run open-loop req3 once" },
    [pscustomobject]@{ Name = "req3.first_theta";  Symbol = "req3_open_loop";     Offset = 4;  Type = "float"; Note = "open-loop first theta, deg" },
    [pscustomobject]@{ Name = "req3.first_hold";   Symbol = "req3_open_loop";     Offset = 8;  Type = "u32";   Note = "open-loop first hold, ms" },
    [pscustomobject]@{ Name = "req3.second_theta"; Symbol = "req3_open_loop";     Offset = 12; Type = "float"; Note = "open-loop second theta, deg" },
    [pscustomobject]@{ Name = "req3.second_hold";  Symbol = "req3_open_loop";     Offset = 16; Type = "u32";   Note = "open-loop second hold, ms" },
    [pscustomobject]@{ Name = "req3.final_theta";  Symbol = "req3_open_loop";     Offset = 20; Type = "float"; Note = "open-loop final theta, deg" }
)

$Fields = @{}
foreach ($field in $FieldList) {
    $Fields[$field.Name] = $field
}

$Presets = @{
    safe = @(
        @("ball.kp", "0.010"),
        @("ball.kd", "0.0000"),
        @("ball.theta_limit", "1.20"),
        @("ball.vel_alpha", "0.20"),
        @("beam.rate", "80"),
        @("beam.rpm_limit", "150")
    )
    faster = @(
        @("ball.kp", "0.012"),
        @("ball.kd", "0.0004"),
        @("ball.theta_limit", "1.50"),
        @("ball.vel_alpha", "0.18"),
        @("beam.rate", "100"),
        @("beam.rpm_limit", "180")
    )
    strong = @(
        @("ball.kp", "0.015"),
        @("ball.kd", "0.0006"),
        @("ball.theta_limit", "1.80"),
        @("ball.vel_alpha", "0.15"),
        @("beam.rate", "120"),
        @("beam.rpm_limit", "220")
    )
    req3 = @(
        @("vision.enable", "1"),
        @("vision.first", "50"),
        @("vision.final", "-50"),
        @("vision.band", "10"),
        @("vision.stable_ms", "300"),
        @("vision.limit_ms", "5000"),
        @("vision.timeout_ms", "200"),
        @("vision.refresh_ms", "200"),
        @("vision.send_now", "1")
    )
    center = @(
        @("ball.target", "0"),
        @("vision.cmd_mode", "1"),
        @("vision.target", "0"),
        @("vision.send_now", "1")
    )
}

function Convert-ValueForWrite {
    param(
        [string]$Type,
        [string]$ValueText
    )

    $text = $ValueText.Trim()
    if ($text -match '^(on|true)$') { $text = "1" }
    if ($text -match '^(off|false)$') { $text = "0" }

    switch ($Type) {
        "float" {
            $value = [single]::Parse($text, $Culture)
            $word = [BitConverter]::ToUInt32([BitConverter]::GetBytes($value), 0)
            return [pscustomobject]@{ Width = "w4"; Hex = ("0x{0:X8}" -f $word); Display = $value.ToString("G9", $Culture) }
        }
        "u8" {
            $value = [byte]::Parse($text, $Culture)
            return [pscustomobject]@{ Width = "w1"; Hex = ("0x{0:X2}" -f $value); Display = $value.ToString($Culture) }
        }
        "i16" {
            $value = [int16]::Parse($text, $Culture)
            $word = [BitConverter]::ToUInt16([BitConverter]::GetBytes($value), 0)
            return [pscustomobject]@{ Width = "w2"; Hex = ("0x{0:X4}" -f $word); Display = $value.ToString($Culture) }
        }
        "u32" {
            $value = [uint32]::Parse($text, $Culture)
            return [pscustomobject]@{ Width = "w4"; Hex = ("0x{0:X8}" -f $value); Display = $value.ToString($Culture) }
        }
        default {
            throw "Unsupported type: $Type"
        }
    }
}

function New-WriteOperation {
    param(
        [hashtable]$Symbols,
        [string]$FieldName,
        [string]$ValueText
    )

    if (-not $Fields.ContainsKey($FieldName)) {
        throw "Unknown field: $FieldName. Use 'list' to see supported fields."
    }

    $field = $Fields[$FieldName]
    $addr = [uint32]($Symbols[$field.Symbol].Address + $field.Offset)
    $encoded = Convert-ValueForWrite -Type $field.Type -ValueText $ValueText
    $line = "{0} 0x{1:X8} {2}" -f $encoded.Width, $addr, $encoded.Hex
    return [pscustomobject]@{
        Command = $line
        Field = $field
        Address = $addr
        Value = $encoded.Display
    }
}

function Invoke-JLinkScript {
    param([string[]]$Operations)

    Resolve-Tools

    $jlinkCommands = New-Object System.Collections.Generic.List[string]
    $jlinkCommands.Add("device $Device")
    $jlinkCommands.Add("if $Interface")
    $jlinkCommands.Add("speed $Speed")
    $jlinkCommands.Add("connect")
    foreach ($operation in $Operations) {
        $jlinkCommands.Add($operation)
    }
    if (-not $NoGo) {
        $jlinkCommands.Add("g")
    }
    $jlinkCommands.Add("q")

    $scriptPath = Join-Path $env:TEMP ("live_tune_{0}.jlink" -f ([guid]::NewGuid().ToString("N")))
    Set-Content -LiteralPath $scriptPath -Value ($jlinkCommands -join [Environment]::NewLine) -Encoding ASCII

    try {
        if ($DryRun) {
            Write-Host "Dry run J-Link script:"
            Get-Content -LiteralPath $scriptPath | ForEach-Object { Write-Host $_ }
            return ""
        }
        $output = (& $JLinkPath -CommanderScript $scriptPath 2>&1) -join "`n"
        if ($LASTEXITCODE -ne 0 -or $output -match "(?i)(cannot connect|can not connect|failed to connect|unknown command|\bERROR\b)") {
            throw "J-Link command failed:`n$output"
        }
        return $output
    } finally {
        Remove-Item -LiteralPath $scriptPath -ErrorAction SilentlyContinue
    }
}

function Read-U32 {
    param(
        [hashtable]$Symbols,
        [uint32]$Address
    )

    $aligned = [uint32]($Address - ($Address % 4))
    $output = Invoke-JLinkScript -Operations @("mem32 0x{0:X8} 1" -f $aligned)
    $addrText = "{0:X8}" -f $aligned

    foreach ($line in ($output -split "`r?`n")) {
        if ($line -match $addrText -and $line -match "(?i)(?:=|:)\s*(?<word>[0-9A-F]{8})") {
            return [Convert]::ToUInt32($Matches.word, 16)
        }
    }

    throw "Could not parse J-Link mem32 output. Raw output:`n$output"
}

function Decode-FieldValue {
    param(
        [string]$Type,
        [uint32]$Word,
        [int]$ShiftBits
    )

    switch ($Type) {
        "float" {
            return [BitConverter]::ToSingle([BitConverter]::GetBytes($Word), 0).ToString("G9", $Culture)
        }
        "u8" {
            return (($Word -shr $ShiftBits) -band 0xFF).ToString($Culture)
        }
        "i16" {
            $raw = (($Word -shr $ShiftBits) -band 0xFFFF)
            if ($raw -ge 0x8000) {
                $raw -= 0x10000
            }
            return ([int]$raw).ToString($Culture)
        }
        "u32" {
            return $Word.ToString($Culture)
        }
        default {
            throw "Unsupported type: $Type"
        }
    }
}

function Show-Fields {
    param([hashtable]$Symbols)

    $rows = foreach ($field in $FieldList) {
        $addr = [uint32]($Symbols[$field.Symbol].Address + $field.Offset)
        [pscustomobject]@{
            Field = $field.Name
            Type = $field.Type
            Address = ("0x{0:X8}" -f $addr)
            Note = $field.Note
        }
    }
    $rows | Format-Table -AutoSize | Out-Host
}

function Show-Watch {
    param([hashtable]$Symbols)

    Write-Host "Useful Keil Watch variables:"
    @(
        "ball_param",
        "ball_state",
        "beam_param",
        "beam_ball_theta_cmd_deg",
        "beam_theta_cmd_total",
        "beam_motor_rpm_cmd",
        "beam_current_cmd",
        "vision_mode1_req3",
        "vision_mode1_req3_state",
        "vision_control_valid",
        "vision_x_mm",
        "vision_cmd_target_mm"
    ) | ForEach-Object { Write-Host "  $_" }

    Write-Host ""
    Write-Host "Resolved base addresses:"
    foreach ($name in $WantedSymbols) {
        $symbol = $Symbols[$name]
        Write-Host ("  {0,-24} 0x{1:X8} size {2}" -f $name, $symbol.Address, $symbol.Size)
    }
}

function Show-Help {
    Write-Host "Live tune commands:"
    Write-Host "  set <field> <value> [<field> <value> ...]"
    Write-Host "  get <field>"
    Write-Host "  preset safe | faster | strong | req3 | center"
    Write-Host "  list"
    Write-Host "  watch"
    Write-Host "  addr"
    Write-Host "  help"
    Write-Host "  quit"
    Write-Host ""
    Write-Host "Examples:"
    Write-Host "  set ball.kp 0.012"
    Write-Host "  set ball.kp 0.012 ball.kd 0.0004 ball.theta_limit 1.5"
    Write-Host "  preset faster"
}

function Invoke-TuneCommand {
    param(
        [hashtable]$Symbols,
        [string]$Line
    )

    $line = $Line.Trim()
    if ([string]::IsNullOrWhiteSpace($line)) {
        return $true
    }

    $parts = @($line -split "\s+" | Where-Object { $_ -ne "" })
    $verb = $parts[0].ToLowerInvariant()

    switch ($verb) {
        "quit" { return $false }
        "exit" { return $false }
        "help" {
            Show-Help
            return $true
        }
        "list" {
            Show-Fields -Symbols $Symbols
            return $true
        }
        "watch" {
            Show-Watch -Symbols $Symbols
            return $true
        }
        "addr" {
            Show-Watch -Symbols $Symbols
            return $true
        }
        "preset" {
            if ($parts.Count -ne 2) {
                throw "Usage: preset <safe|faster|strong|req3|center>"
            }
            $name = $parts[1].ToLowerInvariant()
            if (-not $Presets.ContainsKey($name)) {
                throw "Unknown preset: $name"
            }
            $ops = New-Object System.Collections.Generic.List[string]
            $reports = New-Object System.Collections.Generic.List[object]
            foreach ($pair in $Presets[$name]) {
                $op = New-WriteOperation -Symbols $Symbols -FieldName $pair[0] -ValueText $pair[1]
                $ops.Add($op.Command)
                $reports.Add($op)
            }
            [void](Invoke-JLinkScript -Operations $ops.ToArray())
            foreach ($report in $reports) {
                Write-Host ("OK {0} = {1} @ 0x{2:X8}" -f $report.Field.Name, $report.Value, $report.Address)
            }
            return $true
        }
        "set" {
            if ($parts.Count -lt 3 -or (($parts.Count - 1) % 2) -ne 0) {
                throw "Usage: set <field> <value> [<field> <value> ...]"
            }
            $ops = New-Object System.Collections.Generic.List[string]
            $reports = New-Object System.Collections.Generic.List[object]
            for ($i = 1; $i -lt $parts.Count; $i += 2) {
                $op = New-WriteOperation -Symbols $Symbols -FieldName $parts[$i] -ValueText $parts[$i + 1]
                $ops.Add($op.Command)
                $reports.Add($op)
            }
            [void](Invoke-JLinkScript -Operations $ops.ToArray())
            foreach ($report in $reports) {
                Write-Host ("OK {0} = {1} @ 0x{2:X8}" -f $report.Field.Name, $report.Value, $report.Address)
            }
            return $true
        }
        "get" {
            if ($parts.Count -ne 2) {
                throw "Usage: get <field>"
            }
            $fieldName = $parts[1]
            if (-not $Fields.ContainsKey($fieldName)) {
                throw "Unknown field: $fieldName"
            }
            $field = $Fields[$fieldName]
            $addr = [uint32]($Symbols[$field.Symbol].Address + $field.Offset)
            $word = Read-U32 -Symbols $Symbols -Address $addr
            $shift = [int](($addr % 4) * 8)
            $value = Decode-FieldValue -Type $field.Type -Word $word -ShiftBits $shift
            Write-Host ("{0} = {1} @ 0x{2:X8}" -f $field.Name, $value, $addr)
            return $true
        }
        default {
            throw "Unknown command: $verb. Type 'help'."
        }
    }
}

$Symbols = Resolve-Symbols
Write-Host "Live tune ready."
Write-Host ("Project : {0}" -f $ProjectRoot)
Write-Host ("J-Link : {0}" -f $JLinkPath)
if (-not [string]::IsNullOrWhiteSpace($AxfPath)) { Write-Host ("AXF    : {0}" -f $AxfPath) }
if (-not [string]::IsNullOrWhiteSpace($MapPath)) { Write-Host ("MAP    : {0}" -f $MapPath) }
Write-Host ("Target : {0}, {1}, {2} kHz" -f $Device, $Interface, $Speed)
Write-Host "Type 'help' for commands."

if (-not [string]::IsNullOrWhiteSpace($Command)) {
    [void](Invoke-TuneCommand -Symbols $Symbols -Line $Command)
    exit 0
}

while ($true) {
    try {
        $line = Read-Host "tune"
        $keepGoing = Invoke-TuneCommand -Symbols $Symbols -Line $line
        if (-not $keepGoing) {
            break
        }
    } catch {
        Write-Host ("ERROR: {0}" -f $_.Exception.Message) -ForegroundColor Red
    }
}



