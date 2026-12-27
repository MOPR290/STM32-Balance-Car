param(
    [ValidatePattern('^COM[0-9]{1,3}$')][string]$Port,
    [ValidateRange(1,65535)][int]$BridgePort=9126
)
$ErrorActionPreference='Stop'
if (!$Port) {
    Write-Host ('Available ports: ' + ([System.IO.Ports.SerialPort]::GetPortNames() -join ', '))
    $Port=Read-Host 'B board COM port (e.g. COM3)'
}
if ($Port -notmatch '^COM[0-9]{1,3}$') { throw 'Invalid COM port' }
$serial=[System.IO.Ports.SerialPort]::new($Port,460800,[System.IO.Ports.Parity]::None,8,[System.IO.Ports.StopBits]::One)
$client=[System.Net.Sockets.TcpClient]::new()
try {
    $serial.DtrEnable=$false
    $serial.RtsEnable=$false
    $serial.WriteTimeout=70
    $serial.ReadTimeout=40
    $client.NoDelay=$true
    $client.SendTimeout=70
    $client.Connect('127.0.0.1',$BridgePort)
    $stream=$client.GetStream()
    $serial.Open()
    $serial.DiscardInBuffer()
    Write-Host "$Port <-> 127.0.0.1:$BridgePort   Ctrl+C to stop"
    $scan=[byte[]]::new(2048)
    $cmd=[byte[]]::new(12)
    $used=0
    while ($true) {
        if ($client.Client.Poll(0,[System.Net.Sockets.SelectMode]::SelectRead) -and !$client.Available) {break}
        if ($stream.DataAvailable) {
            $count=$stream.Read($cmd,$used,12-$used)
            if (!$count) {break}
            $used+=$count
            if ($used -eq 12) {
                if ($cmd[0] -ne 76 -or $cmd[1] -ne 67 -or $cmd[2] -ne 1 -or $cmd[9] -ne 0) {throw 'Expected LC Type 1'}
                if ($client.Available -ge 12) {throw 'Command backlog'}
                $serial.Write($cmd,0,12)
                $used=0
            }
        }
        $waiting=$serial.BytesToRead
        if ($waiting -gt 4096) {throw 'Scan backlog'}
        if ($waiting) {
            $n=$serial.Read($scan,0,[math]::Min($scan.Length,$waiting))
            $stream.Write($scan,0,$n)
        } else {
            [System.Threading.Thread]::Sleep(2)
        }
    }
} finally {
    $client.Dispose()
    $serial.Dispose()
}
