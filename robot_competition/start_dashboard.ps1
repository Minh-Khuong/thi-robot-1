param(
    [string]$Master = "",
    [string]$Cam1 = "",
    [string]$Cam2 = "",
    [int]$Port = 5050,
    [switch]$NoYolo
)

Clear-Host
# Dọn sạch mọi tiến trình dashboard_app.py cũ đang chạy ngầm để tránh kẹt cổng / nhân đôi
Get-CimInstance Win32_Process -ErrorAction SilentlyContinue |
    Where-Object { $_.CommandLine -like "*dashboard_app.py*" -and $_.Name -in @("py.exe","python.exe") } |
    ForEach-Object { Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue }
Start-Sleep -Milliseconds 400

Write-Host "==============================================================" -ForegroundColor Cyan
Write-Host "   ROBOT THU HOACH THONG MINH - TRUNG TAM DIEU KHIEN (V4)     " -ForegroundColor Cyan
Write-Host "==============================================================" -ForegroundColor Cyan
Write-Host "  Dashboard : http://127.0.0.1:$Port" -ForegroundColor Green
Write-Host "  E-STOP    : Bam nut DO tren web hoac phim SPACE" -ForegroundColor Red
Write-Host "  He thong  : 1 ESP32-S3 (All-in-One) + 2 CAM + BTS + PCA9685" -ForegroundColor Gray
Write-Host "==============================================================" -ForegroundColor Cyan
Write-Host ""

$scriptPath = Join-Path $PSScriptRoot "dashboard_app.py"
$argsList = @($scriptPath, "--port", $Port)
if ($Master) { $argsList += @("--master", $Master) }
if ($Cam1)   { $argsList += @("--cam1",   $Cam1) }
if ($Cam2)   { $argsList += @("--cam2",   $Cam2) }
if ($NoYolo) { $argsList += "--no-yolo" }

& py @argsList
