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

$logPath = Join-Path (Split-Path -Parent $MyInvocation.MyCommand.Path) "bt_log.txt"

Add-Type -TypeDefinition @'
using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Ports;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;

public static class BtController {
  [DllImport("user32.dll")]
  private static extern short GetAsyncKeyState(int vKey);

  private static readonly object extraLock = new object();
  private static readonly Queue<char> extraQueue = new Queue<char>();
  private static readonly object dataLock = new object();

  private static volatile char currentCmd = 'S';
  private static volatile bool running = true;
  private static volatile string statusMsg = "Dang ket noi...";
  private static volatile string angleMsg = "(cho du lieu goc tu xe...)";
  private static volatile string motorMsg = "(cho du lieu dong co tu xe...)";

  // 8 gia tri thong so nhan live tu STM32 (index 1..8)
  private static readonly string[] paramValues = new string[] {
    "", "-1.5", "55.0", "2.8", "62.0", "200", "2.0", "2.2", "0.8"
  };

  private static bool IsDown(int vk) {
    return (GetAsyncKeyState(vk) & 0x8000) != 0;
  }

  private static void EnqueueExtra(char ch) {
    lock (extraLock) {
      if (extraQueue.Count < 16) extraQueue.Enqueue(ch);
    }
  }

  private static SerialPort OpenPort(string portName, int baud) {
    var sp = new SerialPort(portName, baud, Parity.None, 8, StopBits.One);
    sp.WriteTimeout = 1000;
    sp.ReadTimeout = 100;
    sp.DtrEnable = false;
    sp.RtsEnable = false;
    sp.Open();
    return sp;
  }

  private static string FitWidth(string text, int width) {
    if (width <= 2) return text;
    int maxLen = width - 2;
    if (text.Length > maxLen) return text.Substring(0, maxLen);
    return text.PadRight(maxLen);
  }

  private static Dictionary<string, string> ParsePairs(string line) {
    var map = new Dictionary<string, string>();
    string[] parts = line.Split(new char[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
    foreach (string p in parts) {
      int eq = p.IndexOf('=');
      if (eq > 0 && eq < p.Length - 1) {
        map[p.Substring(0, eq)] = p.Substring(eq + 1);
      }
    }
    return map;
  }

  private static string GetVal(Dictionary<string, string> map, string key) {
    string v;
    return map.TryGetValue(key, out v) ? v : "?";
  }

  private static string StateName(string code) {
    switch (code) {
      case "0": return "KHOI_DONG";
      case "1": return "DANG_CHAY";
      case "3": return "LOI_MPU";
      case "4": return "TRE_VONG";
      case "5": return "LOI_INIT";
      case "6": return "TAM_DUNG";
      case "7": return "BAT_DAY";
      default:  return code;
    }
  }

  private static void UpdateTelemetry(string line) {
    var m = ParsePairs(line);
    angleMsg = string.Format(
      "HienTai={0} | Dat={1} | Tam={2} | BuTuDong={3} | GocLai={4}",
      GetVal(m, "X"), GetVal(m, "D"), GetVal(m, "C"), GetVal(m, "B"), GetVal(m, "K")
    );
    motorMsg = string.Format(
      "TocDo={0} | TinCanBang={1} | Trai={2} | Phai={3} | KhanCap={4} | {5}",
      GetVal(m, "V"), GetVal(m, "H"), GetVal(m, "L"), GetVal(m, "R"),
      GetVal(m, "U"), StateName(GetVal(m, "S"))
    );
  }

  private static void UpdateParams(string line) {
    var m = ParsePairs(line);
    string[] keys = new string[] { "", "1:C", "2:KP", "3:KD", "4:KH", "5:SP", "6:DT", "7:BT", "8:DC" };
    lock (dataLock) {
      for (int i = 1; i <= 8; i++) {
        string v;
        if (m.TryGetValue(keys[i], out v)) {
          paramValues[i] = v;
        }
      }
    }
  }

  private static string[] SnapshotParams() {
    var copy = new string[9];
    lock (dataLock) {
      Array.Copy(paramValues, copy, 9);
    }
    return copy;
  }

  private static void WriteRow(int row, string text, ConsoleColor fg, ConsoleColor bg) {
    Console.SetCursorPosition(0, row);
    Console.ForegroundColor = fg;
    Console.BackgroundColor = bg;
    Console.Write(text);
    Console.ResetColor();
  }

  public static void Run(string portName, int baud, string logPath) {
    running = true;
    currentCmd = 'S';
    lock (extraLock) { extraQueue.Clear(); }
    statusMsg = "Dang ket noi " + portName + "...";
    angleMsg = "(cho du lieu goc tu xe...)";
    motorMsg = "(cho du lieu dong co tu xe...)";

    var ioThread = new Thread(() => {
      SerialPort sp = null;
      char lastSent = '\0';
      long lastSentTick = 0;
      int errCount = 0;
      var rxBuf = new StringBuilder(160);
      byte[] rxChunk = new byte[128];

      while (running) {
        if (sp == null || !sp.IsOpen) {
          statusMsg = "Dang ket noi " + portName + "...";
          try {
            sp = OpenPort(portName, baud);
            Thread.Sleep(200);
            errCount = 0;
            lastSent = '\0';
            rxBuf.Length = 0;
            statusMsg = "Da ket noi " + portName + " (OK)";
            EnqueueExtra('?');
          } catch (Exception ex) {
            statusMsg = "Cho ket noi " + portName + " (" + ex.Message + ")";
            try { if (sp != null) sp.Dispose(); } catch {}
            sp = null;
            Thread.Sleep(800);
            continue;
          }
        }

        // Gui cac lenh menu (1..8, -, +, 0, ?)
        while (true) {
          char extra = '\0';
          lock (extraLock) {
            if (extraQueue.Count > 0) extra = extraQueue.Dequeue();
          }
          if (extra == '\0') break;
          try {
            sp.Write(new byte[] { (byte)extra }, 0, 1);
            errCount = 0;
          } catch {
            errCount++;
            break;
          }
        }

        // Gui lenh dieu khien chinh
        char cmd = currentCmd;
        long now = Environment.TickCount;
        if (cmd != lastSent || (now - lastSentTick) >= 100) {
          try {
            sp.Write(new byte[] { (byte)cmd }, 0, 1);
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

        // Doc telemetry & thong so khong chan tu STM32 gui ve
        try {
          int avail = sp.BytesToRead;
          if (avail > 0) {
            int n = sp.Read(rxChunk, 0, Math.Min(avail, rxChunk.Length));
            for (int i = 0; i < n; i++) {
              char ch = (char)rxChunk[i];
              if (ch == '\n') {
                string line = rxBuf.ToString().Trim();
                rxBuf.Length = 0;
                if (line.StartsWith("X=")) {
                  UpdateTelemetry(line);
                } else if (line.StartsWith("P ")) {
                  UpdateParams(line.Substring(2));
                }
              } else if (ch != '\r' && rxBuf.Length < 150) {
                rxBuf.Append(ch);
              }
            }
          }
        } catch {}

        Thread.Sleep(10);
      }

      try { if (sp != null && sp.IsOpen) sp.Write("S"); } catch {}
      try { if (sp != null && sp.IsOpen) sp.Close(); } catch {}
      try { if (sp != null) sp.Dispose(); } catch {}
    });

    ioThread.IsBackground = true;
    ioThread.Start();

    string[] pLabels = new string[] {
      "",
      "1. Tam can bang",
      "2. KP khi chay",
      "3. KD khi chay",
      "4. KP giu phanh",
      "5. Toc do muc tieu",
      "6. Goc nghieng chay",
      "7. Goc phanh nguoc",
      "8. Ham khi giu lau"
    };
    string[] pSteps = new string[] {
      "", "+-0.1", "+-2.0", "+-0.2", "+-2.0", "+-20", "+-0.2", "+-0.2", "+-0.2"
    };
    string[] pHints = new string[] {
      "",
      "Can luc tien / lui",
      "Luc giu 2 banh luc chay",
      "Giam rung lac luc chay",
      "Luc gong khi tha nut",
      "Toc do chay (200 = 20%)",
      "Goc nghieng toi da luc chay",
      "Goc nghieng nguoc luc dung",
      "Giam goc ti le nghich theo s"
    };

    try { Console.Clear(); } catch {}
    try { Console.CursorVisible = false; } catch {}

    Console.ForegroundColor = ConsoleColor.Cyan;
    Console.WriteLine("=================== DIEU KHIEN & MENU TINH CHINH XE CAN BANG =================");
    Console.ResetColor();
    Console.WriteLine("Lai : W/S/A/D (giu 2 phim di cheo) | Z=Ngat dong co | Y=Bat lai | Q/ESC=Thoat");
    Console.WriteLine("Menu: Len/Xuong (hoac 1..8) chon | Trai/Phai (hoac -/+) chinh | 0=MacDinh | P=Luu");
    Console.WriteLine("==============================================================================");

    int rowStatus = Console.CursorTop;
    Console.WriteLine(); // Trang thai
    Console.WriteLine(); // Goc xe
    Console.WriteLine(); // Dong co
    Console.WriteLine("------------------------------------------------------------------------------");
    Console.WriteLine(" Chon | Thong so             | Gia tri | Buoc  | Tac dung");
    Console.WriteLine("------+----------------------+---------+-------+------------------------------");
    int rowMenuStart = Console.CursorTop;
    for (int i = 0; i < 8; i++) Console.WriteLine();
    Console.WriteLine("------------------------------------------------------------------------------");
    int rowNote = Console.CursorTop;
    Console.WriteLine(); // Ghi chu
    Console.WriteLine(); // Lenh

    string lastFrame = "";
    string noteMsg = "Dang chon " + pLabels[1] + " (bam Trai/Phai hoac -/+ de chinh)";
    int selectedIdx = 1;
    bool motorKilled = false;
    long unlockUntilTick = 0;

    bool[] prevNum = new bool[9];
    bool prevUp = false;
    bool prevDown = false;
    bool prevZero = false;
    bool prevDec = false;
    bool prevInc = false;
    bool prevSave = false;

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

      // Mui ten Len/Xuong di chuyen menu
      bool upDown = IsDown(0x26);
      bool dnDown = IsDown(0x28);
      if (upDown && !prevUp) {
        selectedIdx = (selectedIdx <= 1) ? 8 : (selectedIdx - 1);
        EnqueueExtra((char)('0' + selectedIdx));
        noteMsg = "Dang chon " + pLabels[selectedIdx] + " (Trai/Phai hoac -/+ de chinh)";
      } else if (dnDown && !prevDown) {
        selectedIdx = (selectedIdx >= 8) ? 1 : (selectedIdx + 1);
        EnqueueExtra((char)('0' + selectedIdx));
        noteMsg = "Dang chon " + pLabels[selectedIdx] + " (Trai/Phai hoac -/+ de chinh)";
      }
      prevUp = upDown;
      prevDown = dnDown;

      // Phim 1..8 chon nhanh
      for (int idx = 1; idx <= 8; idx++) {
        bool down = IsDown(0x30 + idx);
        if (down && !prevNum[idx]) {
          selectedIdx = idx;
          EnqueueExtra((char)('0' + idx));
          noteMsg = "Dang chon " + pLabels[idx] + " (Trai/Phai hoac -/+ de chinh)";
        }
        prevNum[idx] = down;
      }

      bool zeroDown = IsDown(0x30);
      if (zeroDown && !prevZero) {
        EnqueueExtra('0');
        noteMsg = "Da dat lai tat ca 8 thong so ve mac dinh!";
      }
      prevZero = zeroDown;

      // Trai/- giam, Phai/+ tang (ho tro ca Numpad)
      bool decDown = IsDown(0x25) || IsDown(0xBD) || IsDown(0x6D);
      bool incDown = IsDown(0x27) || IsDown(0xBB) || IsDown(0x6B);
      if (decDown && !prevDec) {
        EnqueueExtra('-');
        noteMsg = "Giam (-) " + pLabels[selectedIdx];
      } else if (incDown && !prevInc) {
        EnqueueExtra('+');
        noteMsg = "Tang (+) " + pLabels[selectedIdx];
      }
      prevDec = decDown;
      prevInc = incDown;

      bool saveKey = IsDown(0x50); // P
      if (saveKey && !prevSave) {
        string ts = DateTime.Now.ToString("HH:mm:ss");
        var pv = SnapshotParams();
        string pDump = string.Format(
          "Tam={0} KP_Chay={1} KD_Chay={2} KP_Giu={3} TocDo={4} GocChay={5} GocPhanh={6} GiamLau={7}",
          pv[1], pv[2], pv[3], pv[4], pv[5], pv[6], pv[7], pv[8]
        );
        try {
          File.AppendAllText(logPath,
            "[" + ts + "] Lenh=" + currentCmd + " | Goc: " + angleMsg + " | DongCo: " + motorMsg + Environment.NewLine +
            "[" + ts + "] ThongSo: " + pDump + Environment.NewLine,
            Encoding.UTF8);
          noteMsg = "Da luu Live + 8 thong so vao bt_log.txt (" + ts + ")";
        } catch (Exception ex) {
          noteMsg = "Loi luu log: " + ex.Message;
        }
      }
      prevSave = saveKey;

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

      int width = 80;
      try { width = Console.WindowWidth; } catch {}
      var vals = SnapshotParams();
      string modeStr = motorKilled ? "DA NGAT DONG CO (Bam Y de bat lai)" : c.ToString();

      string lStatus = FitWidth("Trang thai : " + statusMsg, width);
      string lAngle  = FitWidth("Goc xe     : " + angleMsg, width);
      string lMotor  = FitWidth("Dong co    : " + motorMsg, width);
      string lNote   = FitWidth("Ghi chu    : " + noteMsg, width);
      string lCmd    = FitWidth("Lenh       : " + modeStr, width);

      var sbKey = new StringBuilder(512);
      sbKey.Append(lStatus).Append(lAngle).Append(lMotor).Append(lNote).Append(lCmd).Append(selectedIdx);
      string[] menuRows = new string[8];
      for (int i = 1; i <= 8; i++) {
        string mark = (i == selectedIdx) ? " >>> " : "     ";
        string rowText = string.Format("{0} | {1,-20} | {2,7} | {3,-5} | {4}",
          mark, pLabels[i], vals[i], pSteps[i], pHints[i]);
        menuRows[i - 1] = FitWidth(rowText, width);
        sbKey.Append(menuRows[i - 1]);
      }

      string frameKey = sbKey.ToString();
      if (frameKey != lastFrame) {
        try {
          ConsoleColor defaultBg = Console.BackgroundColor;
          WriteRow(rowStatus,     lStatus, ConsoleColor.Green,  defaultBg);
          WriteRow(rowStatus + 1, lAngle,  ConsoleColor.White,  defaultBg);
          WriteRow(rowStatus + 2, lMotor,  ConsoleColor.White,  defaultBg);
          for (int i = 0; i < 8; i++) {
            bool isSel = (i + 1 == selectedIdx);
            WriteRow(
              rowMenuStart + i,
              menuRows[i],
              isSel ? ConsoleColor.Black : ConsoleColor.Gray,
              isSel ? ConsoleColor.Yellow : defaultBg
            );
          }
          WriteRow(rowNote,     lNote, ConsoleColor.Cyan, defaultBg);
          WriteRow(rowNote + 1, lCmd,  motorKilled ? ConsoleColor.Red : ConsoleColor.Yellow, defaultBg);
        } catch {}
        lastFrame = frameKey;
      }

      while (Console.KeyAvailable) {
        Console.ReadKey(true);
      }
      Thread.Sleep(20);
    }

    ioThread.Join(1500);
    try { Console.ResetColor(); Console.CursorVisible = true; } catch {}
    try { Console.SetCursorPosition(0, rowNote + 2); } catch {}
    Console.WriteLine("\nDa ngat ket noi " + portName + ".");
  }
}
'@

[BtController]::Run($PortName, $BaudRate, $logPath)
