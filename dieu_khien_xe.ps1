param(
  [string]$PortName = "AUTO",
  [int]$BaudRate = 9600
)

if ([string]::IsNullOrWhiteSpace($PortName) -or $PortName -ieq "AUTO") {
  $hc05Port = Get-PnpDevice -Class Ports -ErrorAction SilentlyContinue |
    Where-Object { $_.InstanceId -match '002601030582' -and $_.FriendlyName -match '\((COM\d+)\)' } |
    Select-Object -First 1
  if ($hc05Port -and $hc05Port.FriendlyName -match '\((COM\d+)\)') {
    $PortName = $Matches[1]
    Write-Host "Tu dong tim thay HC-05 Outgoing: $PortName" -ForegroundColor Green
  } else {
    $PortName = "COM9"
    Write-Host "Khong tim thay MAC HC-05, thu mac dinh: $PortName" -ForegroundColor Yellow
  }
}

Add-Type -TypeDefinition @'
using System;
using System.Diagnostics;
using System.IO.Ports;
using System.Runtime.InteropServices;
using System.Threading;

public static class BtController {
  [DllImport("user32.dll")]
  private static extern short GetAsyncKeyState(int vKey);

  private static volatile char currentCmd = 'S';
  private static volatile bool running = true;
  private static volatile string statusMsg = "Dang ket noi...";

  private static bool IsDown(int vk) {
    return (GetAsyncKeyState(vk) & 0x8000) != 0;
  }

  private static SerialPort OpenPort(string portName, int baud) {
    var sp = new SerialPort(portName, baud, Parity.None, 8, StopBits.One);
    sp.WriteTimeout = 1000;
    sp.ReadTimeout = 300;
    sp.DtrEnable = false;
    sp.RtsEnable = false;
    sp.Open();
    return sp;
  }

  private static string CleanMsg(string s) {
    if (string.IsNullOrEmpty(s)) return "";
    return s.Replace("\r", " ").Replace("\n", " ").Trim();
  }

  public static void Run(string portName, int baud) {
    running = true;
    currentCmd = 'S';
    statusMsg = "Dang ket noi " + portName + "...";
    var clock = Stopwatch.StartNew();

    var txThread = new Thread(() => {
      SerialPort sp = null;
      char lastSent = '\0';
      long lastSentMs = -1000;
      int errCount = 0;

      while (running) {
        if (sp == null || !sp.IsOpen) {
          statusMsg = "Dang ket noi " + portName + "...";
          try {
            sp = OpenPort(portName, baud);
            Thread.Sleep(200);
            try { sp.DiscardOutBuffer(); sp.DiscardInBuffer(); } catch {}
            errCount = 0;
            lastSent = '\0';
            lastSentMs = -1000;
            statusMsg = "Da ket noi " + portName + " (OK)";
          } catch (Exception ex) {
            statusMsg = "Cho ket noi " + portName + " (" + CleanMsg(ex.Message) + ")";
            try { if (sp != null) sp.Dispose(); } catch {}
            sp = null;
            Thread.Sleep(1200);
            continue;
          }
        }

        char cmd = currentCmd;
        long nowMs = clock.ElapsedMilliseconds;
        if (cmd != lastSent || (nowMs - lastSentMs) >= 50) {
          try {
            byte[] buf = new byte[] { (byte)cmd };
            sp.Write(buf, 0, 1);
            lastSent = cmd;
            lastSentMs = nowMs;
            errCount = 0;
          } catch {
            errCount++;
            if (errCount >= 3) {
              statusMsg = "Mat song HC-05, dang ket noi lai...";
              try { if (sp != null && sp.IsOpen) sp.Close(); } catch {}
              try { if (sp != null) sp.Dispose(); } catch {}
              sp = null;
              Thread.Sleep(600);
              continue;
            }
          }
        }
        Thread.Sleep(10);
      }

      try { if (sp != null && sp.IsOpen) sp.Write("S"); } catch {}
      try { if (sp != null && sp.IsOpen) sp.Close(); } catch {}
      try { if (sp != null) sp.Dispose(); } catch {}
    });

    txThread.IsBackground = true;
    txThread.Start();

    Console.WriteLine("Giu W/S/A/D hoac Mui ten | Space=Dung | Z=Ngat motor | Y=Bat lai motor | Q/ESC=Thoat");
    string lastLine = "";
    bool motorKilled = false;
    long unlockUntilMs = 0;

    while (running) {
      if (IsDown(0x51) || IsDown(0x1B)) { // Q or ESC
        running = false;
        break;
      }

      long nowMs = clock.ElapsedMilliseconds;
      if (IsDown(0x5A)) { // Z = Ngat motor
        motorKilled = true;
      } else if (IsDown(0x59)) { // Y = Bat lai motor
        motorKilled = false;
        unlockUntilMs = nowMs + 250;
      }

      bool stopKey = IsDown(0x20); // Space
      bool w = !stopKey && (IsDown(0x57) || IsDown(0x26)); // W or Up
      bool s = !stopKey && (IsDown(0x53) || IsDown(0x28)); // S or Down
      bool a = !stopKey && (IsDown(0x41) || IsDown(0x25)); // A or Left
      bool d = !stopKey && (IsDown(0x44) || IsDown(0x27)); // D or Right
      if (w && s) { w = false; s = false; }
      if (a && d) { a = false; d = false; }

      char c;
      if (motorKilled) c = 'Z';
      else if (nowMs < unlockUntilMs) c = 'Y';
      else if (w && a) c = 'G';
      else if (w && d) c = 'I';
      else if (s && a) c = 'H';
      else if (s && d) c = 'J';
      else if (w) c = 'F';
      else if (s) c = 'B';
      else if (a) c = 'L';
      else if (d) c = 'R';
      else c = 'S';

      currentCmd = c;

      string cmdStr = motorKilled ? "Z (DA NGAT MOTOR - bam Y bat lai)" : c.ToString();
      string line = string.Format("Trang thai: {0} | Lenh: {1}", statusMsg, cmdStr);
      if (line != lastLine) {
        int pad = Math.Max(0, lastLine.Length - line.Length);
        Console.Write("\r" + line + new string(' ', pad));
        lastLine = line;
      }

      while (Console.KeyAvailable) {
        Console.ReadKey(true);
      }
      Thread.Sleep(15);
    }

    txThread.Join(1500);
    Console.WriteLine("\nDa ngat ket noi " + portName + ".");
  }
}
'@

[BtController]::Run($PortName, $BaudRate)
