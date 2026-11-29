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

  public static void Run(string portName, int baud) {
    running = true;
    currentCmd = 'S';
    statusMsg = "Dang ket noi " + portName + "...";

    var txThread = new Thread(() => {
      SerialPort sp = null;
      char lastSent = '\0';
      long lastSentTick = 0;
      int errCount = 0;

      while (running) {
        if (sp == null || !sp.IsOpen) {
          statusMsg = "Dang ket noi " + portName + "...";
          try {
            sp = OpenPort(portName, baud);
            Thread.Sleep(200);
            errCount = 0;
            lastSent = '\0';
            statusMsg = "Da ket noi " + portName + " (OK)";
          } catch (Exception ex) {
            statusMsg = "Cho ket noi " + portName + " (" + ex.Message + ")";
            try { if (sp != null) sp.Dispose(); } catch {}
            sp = null;
            Thread.Sleep(800);
            continue;
          }
        }

        char cmd = currentCmd;
        long now = Environment.TickCount;
        if (cmd != lastSent || (now - lastSentTick) >= 100) {
          try {
            byte[] buf = new byte[] { (byte)cmd };
            sp.Write(buf, 0, 1);
            lastSent = cmd;
            lastSentTick = now;
            errCount = 0;
          } catch {
            errCount++;
            if (errCount >= 3) {
              statusMsg = "Mat song HC-05, dang ket noi lai...";
              try { if (sp != null && sp.IsOpen) sp.Close(); } catch {}
              try { if (sp != null) sp.Dispose(); } catch {}
              sp = null;
              Thread.Sleep(400);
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

    Console.WriteLine("Giu W=Tien, S=Lui, A=Trai, D=Phai (giu 2 phim de di cheo), Z=Ngat dong co, Y=Bat lai, tha tay=Dung, Q/ESC=Thoat");
    string lastLine = "";
    bool motorKilled = false;
    long unlockUntilTick = 0;

    while (running) {
      if (IsDown(0x51) || IsDown(0x1B)) { // Q or ESC
        running = false;
        break;
      }

      if (IsDown(0x5A)) { // Z = Ngat dong co
        motorKilled = true;
      } else if (IsDown(0x59)) { // Y = Bat lai dong co
        if (motorKilled) {
          motorKilled = false;
          unlockUntilTick = Environment.TickCount + 200;
        }
      }

      bool w = IsDown(0x57);
      bool s = IsDown(0x53);
      bool a = IsDown(0x41);
      bool d = IsDown(0x44);

      char c;
      if (motorKilled) {
        c = 'Z';
      } else if (Environment.TickCount < unlockUntilTick) {
        c = 'Y';
      } else if (w && a) c = 'G';
      else if (w && d) c = 'I';
      else if (s && a) c = 'H';
      else if (s && d) c = 'J';
      else if (w) c = 'F';
      else if (s) c = 'B';
      else if (a) c = 'L';
      else if (d) c = 'R';
      else c = 'S';

      currentCmd = c;

      string modeStr = motorKilled ? "DA NGAT DONG CO (Bam Y de bat lai)" : c.ToString();
      string line = string.Format("Trang thai: {0} | Lenh: {1}", statusMsg, modeStr);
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
