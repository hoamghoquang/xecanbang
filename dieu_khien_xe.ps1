param(
  [string]$PortName = "COM10",
  [int]$BaudRate = 9600
)

Add-Type -TypeDefinition @'
using System.Runtime.InteropServices;
public class KeyState {
  [DllImport("user32.dll")]
  public static extern short GetAsyncKeyState(int vKey);
}
'@

Write-Host "Dang ket noi $PortName ($BaudRate baud)..." -ForegroundColor Cyan

$p = New-Object System.IO.Ports.SerialPort $PortName, $BaudRate, None, 8, one
$p.WriteTimeout = 3000
$p.ReadTimeout = 500
$p.DtrEnable = $false
$p.RtsEnable = $false

try {
  $p.Open()
} catch {
  Write-Host "LOI: Khong mo duoc $PortName - $($_.Exception.Message)" -ForegroundColor Red
  Write-Host "Kiem tra: HC-05 da bat nguon chua, dung cong COM Outgoing chua, co app nao khac dang giu $PortName khong." -ForegroundColor Yellow
  exit 1
}

Start-Sleep -Milliseconds 300
Write-Host "Da ket noi $PortName thanh cong!" -ForegroundColor Green
Write-Host "Giu W=Tien, S=Lui, A=Trai, D=Phai (giu 2 phim de di cheo), tha tay=Dung, Q/ESC=Thoat"

$last = ""
$errCount = 0

try {
  while ($true) {
    $q = ([KeyState]::GetAsyncKeyState(0x51) -band 0x8000) -ne 0
    $esc = ([KeyState]::GetAsyncKeyState(0x1B) -band 0x8000) -ne 0
    if ($q -or $esc) { break }

    $w = ([KeyState]::GetAsyncKeyState(0x57) -band 0x8000) -ne 0
    $s = ([KeyState]::GetAsyncKeyState(0x53) -band 0x8000) -ne 0
    $a = ([KeyState]::GetAsyncKeyState(0x41) -band 0x8000) -ne 0
    $d = ([KeyState]::GetAsyncKeyState(0x44) -band 0x8000) -ne 0

    $c = if ($w -and $a) { 'G' }
         elseif ($w -and $d) { 'I' }
         elseif ($s -and $a) { 'H' }
         elseif ($s -and $d) { 'J' }
         elseif ($w) { 'F' }
         elseif ($s) { 'B' }
         elseif ($a) { 'L' }
         elseif ($d) { 'R' }
         else { 'S' }

    try {
      $p.Write($c)
      $errCount = 0
    } catch {
      $errCount++
      Write-Host "`nCanh bao gui lenh ($errCount/5): $($_.Exception.Message)" -ForegroundColor Yellow
      if ($errCount -ge 5) {
        Write-Host "Mat ket noi voi HC-05!" -ForegroundColor Red
        break
      }
    }

    if ($c -ne $last) {
      Write-Host -NoNewline "`rLenh dang gui: $c   "
      $last = $c
    }

    while ([Console]::KeyAvailable) { [void][Console]::ReadKey($true) }
    Start-Sleep -Milliseconds 50
  }
} catch {
  Write-Host "`nLOI: $($_.Exception.Message)" -ForegroundColor Red
} finally {
  try { if ($p.IsOpen) { $p.Write('S') } } catch {}
  try { if ($p.IsOpen) { $p.Close() } } catch {}
  Write-Host "`nDa ngat ket noi $PortName." -ForegroundColor Yellow
}
