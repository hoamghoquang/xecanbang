param(
  [int]$IntervalMs = 100,
  [int]$TclPort = 6666,
  [switch]$Check
)

$ErrorActionPreference = "Stop"

$repoDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$elfPath = Join-Path $repoDir ".pio\build\genericSTM32F103C8\firmware.elf"
$pioPkg = Join-Path $env:USERPROFILE ".platformio\packages"
$openocdExe = Join-Path $pioPkg "tool-openocd\bin\openocd.exe"
$openocdScripts = Join-Path $pioPkg "tool-openocd\openocd\scripts"
$nmExe = Get-ChildItem -Path $pioPkg -Filter "arm-none-eabi-nm.exe" -Recurse -ErrorAction SilentlyContinue |
  Select-Object -First 1 -ExpandProperty FullName

if (-not (Test-Path $elfPath)) {
  Write-Host "[LOI] Khong tim thay $elfPath. Hay chay 'pio run' truoc." -ForegroundColor Red
  exit 1
}
if (-not (Test-Path $openocdExe)) {
  Write-Host "[LOI] Khong tim thay OpenOCD tai $openocdExe" -ForegroundColor Red
  exit 1
}
if (-not $nmExe) {
  Write-Host "[LOI] Khong tim thay arm-none-eabi-nm.exe trong $pioPkg" -ForegroundColor Red
  exit 1
}

# Danh sach bien da ghim (khop voi REVIEW_CAN_BANG_DI_CHUYEN.md)
$watchDefs = @(
  @{ Name = "gocX";             Type = "f32";  Label = "Goc hien tai (deg)" },
  @{ Name = "gocDat";           Type = "f32";  Label = "Goc dat PID (deg)" },
  @{ Name = "gocCanBangDeg";    Type = "f32";  Label = "Goc can bang - / + (deg)" },
  @{ Name = "buGocTuDong";      Type = "f32";  Label = "Bu goc tu dong (deg)" },
  @{ Name = "nghiengDieuKhien"; Type = "f32";  Label = "Goc lai Bluetooth (deg)" },
  @{ Name = "tocDoUocLuong";    Type = "f32";  Label = "Toc do uoc luong (PWM)" },
  @{ Name = "heSoTinCanBang";   Type = "f32";  Label = "He so uu tien lai (0..1)" },
  @{ Name = "lenhTrai";         Type = "i16";  Label = "PWM banh trai" },
  @{ Name = "lenhPhai";         Type = "i16";  Label = "PWM banh phai" },
  @{ Name = "lenhBluetooth";    Type = "char"; Label = "Lenh Bluetooth" },
  @{ Name = "tatDongCo";        Type = "u8";   Label = "Ngat dong co Z/Y" },
  @{ Name = "uuTienCanBang";    Type = "u8";   Label = "Bao ve khan cap" },
  @{ Name = "trangThai";        Type = "stat"; Label = "Trang thai xe" }
)

$symMap = @{}
& $nmExe -S $elfPath | ForEach-Object {
  if ($_ -match '^([0-9a-fA-F]+)\s+[0-9a-fA-F]+\s+[A-Za-z]\s+(\S+)$') {
    $symMap[$Matches[2]] = [Convert]::ToUInt32($Matches[1], 16)
  }
}

$missing = @()
foreach ($w in $watchDefs) {
  if ($symMap.ContainsKey($w.Name)) {
    $w.Addr = $symMap[$w.Name]
  } else {
    $missing += $w.Name
  }
}
if ($missing.Count -gt 0) {
  Write-Host "[LOI] Thieu bien trong firmware.elf: $($missing -join ', '). Hay chay 'pio run' lai." -ForegroundColor Red
  exit 1
}

[uint32]$minAddr = ($watchDefs | ForEach-Object { $_.Addr } | Measure-Object -Minimum).Minimum
[uint32]$maxAddr = ($watchDefs | ForEach-Object { $_.Addr + 4 } | Measure-Object -Maximum).Maximum
[uint32]$baseAddr = $minAddr - ($minAddr % 4)
[uint32]$endAddr = $maxAddr + ((4 - ($maxAddr % 4)) % 4)
[int]$wordCount = [int](($endAddr - $baseAddr) / 4)

if ($Check) {
  Write-Host "ELF_OK base=0x$($baseAddr.ToString('X8')) words=$wordCount vars=$($watchDefs.Count)"
  foreach ($w in $watchDefs) {
    Write-Host ("  {0,-18} 0x{1:X8} ({2})" -f $w.Name, $w.Addr, $w.Type)
  }
  exit 0
}

function Send-OpenOcdTcl {
  param([System.Net.Sockets.NetworkStream]$Stream, [string]$Cmd)
  $bytes = [System.Text.Encoding]::ASCII.GetBytes($Cmd + [char]0x1A)
  $Stream.Write($bytes, 0, $bytes.Length)
  $Stream.Flush()
  $sb = New-Object System.Text.StringBuilder
  $buf = New-Object byte[] 4096
  while ($true) {
    $n = $Stream.Read($buf, 0, $buf.Length)
    if ($n -le 0) { throw "OpenOCD dong ket noi" }
    $chunk = [System.Text.Encoding]::ASCII.GetString($buf, 0, $n)
    $idx = $chunk.IndexOf([char]0x1A)
    if ($idx -ge 0) {
      [void]$sb.Append($chunk.Substring(0, $idx))
      break
    }
    [void]$sb.Append($chunk)
  }
  return $sb.ToString().Trim()
}

function Decode-Status([byte]$v) {
  switch ($v) {
    0 { return "0 (STARTING)" }
    1 { return "1 (RUNNING)" }
    3 { return "3 (MPU_ERROR)" }
    4 { return "4 (LOOP_LATE)" }
    5 { return "5 (INIT_ERROR)" }
    6 { return "6 (PAUSED)" }
    7 { return "7 (STANDING_UP)" }
    default { return "$v (UNKNOWN)" }
  }
}

Write-Host "Dang ket noi ST-Link qua OpenOCD (khong dung CPU)..." -ForegroundColor Cyan

$psi = New-Object System.Diagnostics.ProcessStartInfo
$psi.FileName = $openocdExe
$psi.Arguments = "-s `"$openocdScripts`" -f interface/stlink.cfg -f target/stm32f1x.cfg -c `"gdb_port disabled`" -c `"telnet_port disabled`" -c `"tcl_port $TclPort`" -c `"init`""
$psi.UseShellExecute = $false
$psi.CreateNoWindow = $true
$psi.RedirectStandardOutput = $true
$psi.RedirectStandardError = $true

$proc = New-Object System.Diagnostics.Process
$proc.StartInfo = $psi
[void]$proc.Start()

$client = $null
$stream = $null
$logPath = Join-Path $repoDir "stlink_log.txt"

try {
  $deadline = (Get-Date).AddSeconds(5)
  while ((Get-Date) -lt $deadline) {
    if ($proc.HasExited) {
      $errText = $proc.StandardError.ReadToEnd()
      Write-Host ""
      Write-Host "[LOI] Khong ket noi duoc ST-Link / STM32:" -ForegroundColor Red
      Write-Host $errText
      Write-Host "Goi y: cam chac ST-Link, kiem tra 4 day SWDIO/SWCLK/GND/3.3V, hoac tat nguon motor khi ket noi." -ForegroundColor Yellow
      exit 1
    }
    try {
      $client = New-Object System.Net.Sockets.TcpClient
      $client.ReceiveTimeout = 1500
      $client.SendTimeout = 1500
      $client.Connect("127.0.0.1", $TclPort)
      $stream = $client.GetStream()
      break
    } catch {
      if ($client) { $client.Dispose(); $client = $null }
      Start-Sleep -Milliseconds 120
    }
  }

  if (-not $stream) {
    throw "Het thoi gian cho OpenOCD mo cong $TclPort"
  }

  [Console]::Clear()
  $lastSavedMsg = ""
  $ramBytes = New-Object byte[] ($wordCount * 4)

  while ($true) {
    if ($proc.HasExited) {
      throw "OpenOCD bi ngat ket noi (co the ST-Link bi long day)"
    }

    $resp = Send-OpenOcdTcl -Stream $stream -Cmd ("read_memory 0x{0:X8} 32 {1}" -f $baseAddr, $wordCount)
    $tokens = $resp -split '\s+'
    if ($tokens.Length -lt $wordCount) {
      Start-Sleep -Milliseconds $IntervalMs
      continue
    }

    for ($i = 0; $i -lt $wordCount; $i++) {
      [uint32]$word = [Convert]::ToUInt32($tokens[$i], 16)
      $wb = [BitConverter]::GetBytes($word)
      [Array]::Copy($wb, 0, $ramBytes, $i * 4, 4)
    }

    $vals = @{}
    foreach ($w in $watchDefs) {
      $off = [int]($w.Addr - $baseAddr)
      switch ($w.Type) {
        "f32"  { $vals[$w.Name] = [BitConverter]::ToSingle($ramBytes, $off) }
        "i16"  { $vals[$w.Name] = [BitConverter]::ToInt16($ramBytes, $off) }
        "u8"   { $vals[$w.Name] = $ramBytes[$off] }
        "char" {
          $b = $ramBytes[$off]
          $vals[$w.Name] = if ($b -ge 32 -and $b -le 126) { [char]$b } else { '?' }
        }
        "stat" { $vals[$w.Name] = $ramBytes[$off] }
      }
    }

    # Xu ly phim nong: - / + chinh gocCanBangDeg, S luu log, Q/ESC thoat
    while ([Console]::KeyAvailable) {
      $k = [Console]::ReadKey($true)
      if ($k.Key -eq [ConsoleKey]::Q -or $k.Key -eq [ConsoleKey]::Escape) {
        return
      } elseif ($k.KeyChar -eq '-' -or $k.KeyChar -eq '+' -or $k.KeyChar -eq '=') {
        $delta = if ($k.KeyChar -eq '-') { -0.1 } else { 0.1 }
        [float]$newTrim = [Math]::Round([double]$vals["gocCanBangDeg"] + $delta, 2)
        [uint32]$hexTrim = [BitConverter]::ToUInt32([BitConverter]::GetBytes($newTrim), 0)
        $trimAddr = $symMap["gocCanBangDeg"]
        [void](Send-OpenOcdTcl -Stream $stream -Cmd ("mww 0x{0:X8} 0x{1:X8}" -f $trimAddr, $hexTrim))
        $lastSavedMsg = ("Da chinh gocCanBangDeg -> {0:F2} deg (RAM live)" -f $newTrim)
      } elseif ($k.Key -eq [ConsoleKey]::S) {
        $ts = Get-Date -Format "HH:mm:ss"
        $snap = ("[{0}] gocX={1:F2} gocDat={2:F2} trim={3:F2} bu={4:F2} lai={5:F2} tocDo={6:F1} tin={7:F2} L={8} R={9} BT={10} st={11}" -f `
          $ts, $vals["gocX"], $vals["gocDat"], $vals["gocCanBangDeg"], $vals["buGocTuDong"], `
          $vals["nghiengDieuKhien"], $vals["tocDoUocLuong"], $vals["heSoTinCanBang"], `
          $vals["lenhTrai"], $vals["lenhPhai"], $vals["lenhBluetooth"], $vals["trangThai"])
        Add-Content -Path $logPath -Value $snap -Encoding UTF8
        $lastSavedMsg = "Da luu snapshot vao stlink_log.txt ($ts)"
      }
    }

    [Console]::SetCursorPosition(0, 0)
    $sb = New-Object System.Text.StringBuilder
    [void]$sb.AppendLine("================ LIVE EXPRESSIONS ST-LINK (xecanbang) ================")
    [void]$sb.AppendLine("Phim: - / + chinh gocCanBangDeg (-/+0.1) | S luu snapshot | Q/ESC thoat")
    [void]$sb.AppendLine("----------------------------------------------------------------------")
    [void]$sb.AppendLine(("{0,-18} | {1,-16} | {2}" -f "Bien", "Gia tri", "Mo ta"))
    [void]$sb.AppendLine("-------------------+------------------+-------------------------------")

    foreach ($w in $watchDefs) {
      $v = $vals[$w.Name]
      $fmt = switch ($w.Type) {
        "f32"  { "{0,10:F2}" -f $v }
        "i16"  { "{0,10}" -f $v }
        "u8"   { "{0,10}" -f $v }
        "char" { "       '$v'" }
        "stat" { Decode-Status $v }
      }
      [void]$sb.AppendLine(("{0,-18} | {1,-16} | {2}" -f $w.Name, $fmt, $w.Label).PadRight(72))
    }

    [void]$sb.AppendLine("----------------------------------------------------------------------")
    [void]$sb.AppendLine(($lastSavedMsg).PadRight(72))
    [Console]::Write($sb.ToString())

    Start-Sleep -Milliseconds $IntervalMs
  }
} finally {
  if ($stream) {
    try { [void](Send-OpenOcdTcl -Stream $stream -Cmd "shutdown") } catch {}
    try { $stream.Dispose() } catch {}
  }
  if ($client) { try { $client.Dispose() } catch {} }
  if ($proc -and -not $proc.HasExited) {
    try { $proc.WaitForExit(500) | Out-Null } catch {}
    if (-not $proc.HasExited) { try { $proc.Kill() } catch {} }
  }
  if ($proc) { $proc.Dispose() }
}
