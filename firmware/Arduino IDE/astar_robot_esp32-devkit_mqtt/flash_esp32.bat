@echo off
setlocal
set "PORT=%~1"
if "%PORT%"=="" set "PORT=COM11"

set "CLI=%LOCALAPPDATA%\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
set "SKETCH=%~dp0."
set "FQBN=esp32:esp32:esp32"

if not exist "%CLI%" (
  echo [ERR] arduino-cli.exe tidak ditemukan di: "%CLI%"
  pause
  exit /b 1
)

echo ================================================
echo  Fast Flash ESP32 A* Robot (Port: %PORT%)
echo ================================================
echo [1/2] Compile (memakai cache, jauh lebih cepat)...
"%CLI%" compile --fqbn %FQBN% "%SKETCH%"
if errorlevel 1 (
  echo [ERR] Compile gagal!
  pause
  exit /b 1
)

echo.
echo [2/2] Upload ke %PORT%...
echo       TIPS: Jika muncul "Connecting...", TAHAN tombol BOOT
echo       sampai mulai menulis (Writing at 0x...), lalu lepas.
echo.
"%CLI%" upload -p %PORT% --fqbn %FQBN% "%SKETCH%"
if errorlevel 1 (
  echo [ERR] Upload gagal! Pastikan %PORT% benar dan tahan tombol BOOT saat Connecting...
  pause
  exit /b 1
)

echo.
echo [OK] Flash selesai!
pause
