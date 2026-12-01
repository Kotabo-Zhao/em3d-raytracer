param([string]$Proc = "em3d", [int]$Key = 0x20, [int]$WaitMs = 0)
Add-Type @"
using System;using System.Runtime.InteropServices;
public class W5{
 [DllImport("user32.dll")]public static extern bool SetProcessDPIAware();
 [DllImport("user32.dll")]public static extern IntPtr PostMessageW(IntPtr h,uint m,IntPtr w,IntPtr l);
 [DllImport("user32.dll")]public static extern bool SetForegroundWindow(IntPtr h);
}
"@
[W5]::SetProcessDPIAware() | Out-Null
$p = Get-Process -Name $Proc -ErrorAction SilentlyContinue | Select-Object -First 1
if (-not $p) { Write-Output "NO_PROC"; exit 1 }
$h = $p.MainWindowHandle
[W5]::SetForegroundWindow($h) | Out-Null
[W5]::PostMessageW($h, 0x0100, [IntPtr]$Key, [IntPtr]0) | Out-Null
[W5]::PostMessageW($h, 0x0101, [IntPtr]$Key, [IntPtr]0) | Out-Null
if ($WaitMs -gt 0) { Start-Sleep -Milliseconds $WaitMs }
Write-Output "KEY_SENT $Key"