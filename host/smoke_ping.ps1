param(
    [string]$Port = "",
    [int]$Baud = 921600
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

function Build-Frame([byte]$Cmd, [byte[]]$Payload = @()) {
    [byte[]]$body = @($Cmd, [byte]$Payload.Length) + $Payload
    [byte]$crc = Get-Crc8 $body
    return [byte[]](@(0xAA, 0x55) + $body + @($crc))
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

function Send-And-Read([System.IO.Ports.SerialPort]$Sp, [byte]$Cmd, [byte[]]$Payload = @()) {
    $frame = Build-Frame $Cmd $Payload
    $Sp.DiscardInBuffer()
    $Sp.Write($frame, 0, $frame.Length)

    # Sync on 0xAA 0x55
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
    $calcCrc = Get-Crc8 ([byte[]](@($rsp, [byte]$len) + $pay))
    if ($rxCrc -ne $calcCrc) {
        throw ("CRC mismatch: got 0x{0:X2}, expected 0x{1:X2}" -f $rxCrc, $calcCrc)
    }
    return @{ Rsp = $rsp; Payload = $pay }
}

$ports = [System.IO.Ports.SerialPort]::GetPortNames() | Sort-Object
if (-not $Port) {
    if ($ports.Count -eq 0) {
        Write-Error "No COM ports detected. Please plug in Tang Nano 9K USB-C cable."
        exit 1
    }
    Write-Host "Available COM ports: $($ports -join ', ')"
    $Port = $ports[-1]
    Write-Host "Auto-selected port: $Port (override with -Port COMx)"
}

$sp = New-Object System.IO.Ports.SerialPort $Port, $Baud, 'None', 8, 'One'
$sp.ReadTimeout  = 1000
$sp.WriteTimeout = 1000
$sp.Open()

try {
    Write-Host "`n[1/2] Sending CMD_PING (AA 55 01 00 15) at $Baud bps..."
    $r = Send-And-Read $sp 0x01
    $idStr = [System.Text.Encoding]::ASCII.GetString($r.Payload[0..3])
    $fwMaj = $r.Payload[4]
    $fwMin = $r.Payload[5]
    $clk   = $r.Payload[6]
    $feat  = $r.Payload[7]
    Write-Host ("PASS RSP_PING: ID='{0}' FW=v{1}.{2} BaseClk={3} MHz Features=0x{4:X2}" -f $idStr, $fwMaj, $fwMin, $clk, $feat)

    Write-Host "`n[2/2] Sending CMD_STATUS (live 16-ch pin snapshot in Stage 1)..."
    $s = Send-And-Read $sp 0x05
    $state = $s.Payload[0]
    $flags = $s.Payload[1]
    $chVal = [uint16]($s.Payload[2] -bor ($s.Payload[3] -shl 8))
    $chBin = [Convert]::ToString($chVal, 2).PadLeft(16, '0')
    Write-Host ("PASS RSP_STATUS: State={0} PLL_Lock={1} Live_CH[15:0]=0x{2:X4} ({3})" -f $state, ($flags -band 1), $chVal, $chBin)
} finally {
    $sp.Close()
}
