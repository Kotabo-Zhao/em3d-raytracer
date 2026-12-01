param([string]$Proc="em3d",[string]$Out="$env:TEMP\em3d_shot.png")
Add-Type -AssemblyName System.Drawing
Add-Type @"
using System;using System.Runtime.InteropServices;
public class W3{
 [DllImport("user32.dll")]public static extern bool SetProcessDPIAware();
 [DllImport("user32.dll")]public static extern bool GetWindowRect(IntPtr h,out RECT r);
 [DllImport("user32.dll")]public static extern bool SetForegroundWindow(IntPtr h);
 [DllImport("user32.dll")]public static extern bool ShowWindow(IntPtr h,int c);
 [StructLayout(LayoutKind.Sequential)]public struct RECT{public int L,T,R,B;}
}
"@
[W3]::SetProcessDPIAware()|Out-Null
$p = Get-Process -Name $Proc -ErrorAction SilentlyContinue | Select-Object -First 1
if(-not $p){Write-Output "NO_PROC";exit 1}
$h = $p.MainWindowHandle
if($h -eq [IntPtr]::Zero){Write-Output "NO_HWND";exit 1}
[W3]::ShowWindow($h,9)|Out-Null;[W3]::SetForegroundWindow($h)|Out-Null
Start-Sleep -Milliseconds 500
$r=New-Object W3+RECT;[W3]::GetWindowRect($h,[ref]$r)|Out-Null
$w=$r.R-$r.L;$ht=$r.B-$r.T
$bmp=New-Object System.Drawing.Bitmap $w,$ht
$g=[System.Drawing.Graphics]::FromImage($bmp)
$g.CopyFromScreen($r.L,$r.T,0,0,(New-Object System.Drawing.Size($w,$ht)))
$bmp.Save($Out,[System.Drawing.Imaging.ImageFormat]::Png)
$g.Dispose();$bmp.Dispose()
Write-Output "SAVED $Out ${w}x${ht}"
