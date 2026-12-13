# N2 receive monitor: shows only N2 / N2RX lines. Close other serial programs first.
$p = New-Object System.IO.Ports.SerialPort COM3,115200,None,8,One
$p.ReadTimeout = 500
try { $p.Open() } catch { "OPEN FAIL (close other programs using COM3): $_"; exit }
$buf = ""
while ($true) {
  try { $buf += $p.ReadExisting() } catch {}
  while (($i = $buf.IndexOf("`n")) -ge 0) {
    $line = $buf.Substring(0, $i).Trim(); $buf = $buf.Substring($i + 1)
    if ($line -match "^N2") { "{0}  {1}" -f (Get-Date -Format HH:mm:ss), $line }
  }
  Start-Sleep -Milliseconds 100
}
