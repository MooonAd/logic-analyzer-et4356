param(
    [string]$Port = "COM9",
    [int]$Baud = 921600,
    [int]$NumSamples = 16384,
    [int]$PreTrig = 1024,
    [int]$SampleDiv = 0,
    [int]$ForceTrig = 1,
    [int]$EdgeMode = 0,
    [int]$TrigCh = 0,
    [int]$Iterations = 5
)

$ErrorActionPreference = "Stop"

function Get-Crc8([byte[]]$Data) {
    [byte]$crc = 0
    foreach ($b in $Data) {
        $crc = $crc -bxor $b
        for ($i = 0; $i -lt 8; $i++) {
            if (($crc -band 0x80) -ne 0) {
                $crc = [byte]((($crc -shl 1) -band 0xFF) -bxor 0x07)
            } else {
                $crc = [byte](($crc -shl 1) -band 0xFF)
            }
        }
    }
    return $crc
}

function Get-Crc16([byte[]]$Data) {
    [uint16]$crc = 0xFFFF
    foreach ($b in $Data) {
        $crc = $crc -bxor ([uint16]$b -shl 8)
        for ($i = 0; $i -lt 8; $i++) {
            if (($crc -band 0x8000) -ne 0) {
                $crc = [uint16]((($crc -shl 1) -band 0xFFFF) -bxor 0x1021)
            } else {
                $crc = [uint16](($crc -shl 1) -band 0xFFFF)
            }
        }
    }
    return $crc
}

function Read-Exact([System.IO.Ports.SerialPort]$Sp, [int]$Count) {
    $buf = New-Object byte[] $Count
    $got = 0
    while ($got -lt $Count) {
        $n = $Sp.Read($buf, $got, $Count - $got)
        if ($n -le 0) { throw "Timeout reading serial port ($got/$Count bytes)" }
        $got += $n
    }
    return $buf
}

function Send-ShortCmd([System.IO.Ports.SerialPort]$Sp, [byte]$Cmd, [byte[]]$Payload = @()) {
    [byte[]]$body = @($Cmd, [byte]$Payload.Length) + $Payload
    [byte]$crc = Get-Crc8 $body
    [byte[]]$frame = @(0xAA, 0x55) + $body + @($crc)
    $Sp.DiscardInBuffer()
    $Sp.Write($frame, 0, $frame.Length)

    $b0 = 0
    while ($true) {
        $b = [byte]$Sp.ReadByte()
        if ($b0 -eq 0xAA -and $b -eq 0x55) { break }
        $b0 = $b
    }
    $hdr = Read-Exact $Sp 2
    $rsp = $hdr[0]
    $len = [int]$hdr[1]
    $pay = if ($len -gt 0) { Read-Exact $Sp $len } else { [byte[]]@() }
    $rxCrc = (Read-Exact $Sp 1)[0]
    $calc = Get-Crc8 ([byte[]](@($rsp, [byte]$len) + $pay))
    if ($rxCrc -ne $calc) { throw ("Short reply CRC8 mismatch: got 0x{0:X2} exp 0x{1:X2}" -f $rxCrc, $calc) }
    return @{ Rsp = $rsp; Payload = $pay }
}

function Read-Dump([System.IO.Ports.SerialPort]$Sp, [int]$ExpectedN) {
    [byte[]]$body = @(0x06, 0x00)
    [byte]$crc = Get-Crc8 $body
    [byte[]]$frame = @(0xAA, 0x55, 0x06, 0x00, $crc)
    $Sp.DiscardInBuffer()
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $Sp.Write($frame, 0, $frame.Length)

    $b0 = 0
    while ($true) {
        $b = [byte]$Sp.ReadByte()
        if ($b0 -eq 0xAA -and $b -eq 0x55) { break }
        $b0 = $b
    }
    $rsp = [byte]$Sp.ReadByte()
    if ($rsp -ne 0x86) { throw ("Expected RSP_DATA 0x86, got 0x{0:X2}" -f $rsp) }

    $meta = Read-Exact $Sp 8
    $mode = [int]$meta[0]
    $nEnt = [int]$meta[2] -bor ([int]$meta[3] -shl 8)
    $pOff = [int]$meta[4] -bor ([int]$meta[5] -shl 8)
    $sDiv = [int]$meta[6] -bor ([int]$meta[7] -shl 8)
    if ($nEnt -ne $ExpectedN) { throw "Meta entry_count=$nEnt != expected $ExpectedN" }

    $dataLen = $nEnt * 2
    $data = Read-Exact $Sp $dataLen
    $crcBytes = Read-Exact $Sp 2
    $sw.Stop()

    $rxCrc16 = [uint16]([int]$crcBytes[0] -bor ([int]$crcBytes[1] -shl 8))
    $all = New-Object byte[] (1 + 8 + $dataLen)
    $all[0] = 0x86
    [Array]::Copy($meta, 0, $all, 1, 8)
    [Array]::Copy($data, 0, $all, 9, $dataLen)
    $calcCrc16 = Get-Crc16 $all
    if ($rxCrc16 -ne $calcCrc16) {
        throw ("CRC16 MISMATCH! got=0x{0:X4} exp=0x{1:X4}" -f $rxCrc16, $calcCrc16)
    }
    return @{ Mode = $mode; N = $nEnt; P = $pOff; Div = $sDiv; Data = $data; Crc16 = $calcCrc16; Ms = $sw.ElapsedMilliseconds }
}

$sp = New-Object System.IO.Ports.SerialPort $Port, $Baud, 'None', 8, 'One'
$sp.ReadBufferSize = 65536
$sp.ReadTimeout    = 3000
$sp.WriteTimeout   = 1000
$sp.Open()

try {
    $ping = Send-ShortCmd $sp 0x01
    $idStr = [System.Text.Encoding]::ASCII.GetString($ping.Payload[0..3])
    Write-Host ("PING OK: {0} v{1}.{2} BaseClk={3} MHz" -f $idStr, $ping.Payload[4], $ping.Payload[5], $ping.Payload[6])

    # Build 15-byte CMD_CONFIG payload
    [byte]$flags = ([byte]($ForceTrig -band 1) -shl 1) -bor ([byte]($EdgeMode -band 3) -shl 2)
    [byte[]]$cfg = @(
        [byte]($SampleDiv -band 0xFF), [byte](($SampleDiv -shr 8) -band 0xFF),
        $flags,
        [byte]($TrigCh -band 0x0F),
        0x00, 0x00,  # trig_mask
        0x00, 0x00,  # trig_val
        0x00, 0x00,  # pw_thresh
        [byte]($NumSamples -band 0xFF), [byte](($NumSamples -shr 8) -band 0xFF),
        [byte]($PreTrig -band 0xFF),    [byte](($PreTrig -shr 8) -band 0xFF),
        0x00
    )
    $ack = Send-ShortCmd $sp 0x02 $cfg
    if ($ack.Payload[0] -ne 0) { throw "CMD_CONFIG failed: code=$($ack.Payload[0])" }
    Write-Host "CONFIG OK: N=$NumSamples, P=$PreTrig, div=$SampleDiv, force=$ForceTrig, edge=$EdgeMode, ch=$TrigCh"

    for ($it = 1; $it -le $Iterations; $it++) {
        $arm = Send-ShortCmd $sp 0x03
        if ($arm.Payload[0] -ne 0) { throw "CMD_ARM failed: code=$($arm.Payload[0])" }

        # Poll CMD_STATUS until DONE (state == 4)
        $done = $false
        for ($t = 0; $t -lt 50; $t++) {
            $st = Send-ShortCmd $sp 0x05
            if ($st.Payload[0] -eq 4) { $done = $true; break }
            Start-Sleep -Milliseconds 10
        }
        if (-not $done) { throw "Timeout waiting for capture DONE" }

        $dump = Read-Dump $sp $NumSamples

        # Quick edge-count check on CH0 and CH1
        $ch0Edges = 0; $ch1Edges = 0
        $prev0 = ($dump.Data[0] -band 1)
        $prev1 = (($dump.Data[0] -shr 1) -band 1)
        for ($i = 1; $i -lt $NumSamples; $i++) {
            $b = $dump.Data[$i * 2]
            $c0 = $b -band 1
            $c1 = ($b -shr 1) -band 1
            if ($c0 -ne $prev0) { $ch0Edges++; $prev0 = $c0 }
            if ($c1 -ne $prev1) { $ch1Edges++; $prev1 = $c1 }
        }
        Write-Host ("  [Run {0}/{1}] PASS {2} bytes in {3} ms | CRC16=0x{4:X4} | CH0_edges={5} CH1_edges={6}" -f $it, $Iterations, ($NumSamples*2), $dump.Ms, $dump.Crc16, $ch0Edges, $ch1Edges)
    }
    Write-Host "`nALL $Iterations LIVE HARDWARE DUMP RUNS PASSED (CRC-16 100% MATCH)!"
} finally {
    $sp.Close()
}
