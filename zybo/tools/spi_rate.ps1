# Zybo (COM3, 115200) SPI   "  " 1 . : Ctrl+C
$p = New-Object System.IO.Ports.SerialPort COM3,115200,None,8,One
$p.ReadTimeout = 500
try { $p.Open() } catch { Write-Host "COM3 open failed (is another program using it?): $_"; exit }
$prev = $null; $buf = ""
Write-Host "SPI error monitor (touch the Uno wires)   OK% / CRC% / FORMAT%"
while ($true) {
  try { $buf += $p.ReadExisting() } catch {}
  while (($i = $buf.IndexOf("`n")) -ge 0) {
    $line = $buf.Substring(0, $i).Trim(); $buf = $buf.Substring($i + 1)
    if ($line -match 'SPI: xfers=(\d+) ok=(\d+) crc_err=(\d+) bad_fmt=(\d+)') {
      $cur = @([int]$Matches[1], [int]$Matches[2], [int]$Matches[3], [int]$Matches[4])
      if ($prev -and ($cur[0] -gt $prev[0])) {
        $d = $cur[0] - $prev[0]
        "{0:HH:mm:ss}  OK {1,3:N0}%  CRC {2,3:N0}%  FMT {3,3:N0}%   (last {4} xfers)" -f (Get-Date), (100*($cur[1]-$prev[1])/$d), (100*($cur[2]-$prev[2])/$d), (100*($cur[3]-$prev[3])/$d), $d
      }
      $prev = $cur
    }
  }
  Start-Sleep -Milliseconds 100
}
