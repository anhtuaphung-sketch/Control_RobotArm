@echo off
rem Chay may chu cuc bo trong thu muc file nay, roi mo HMI trong mot cua so rieng
rem (khong co thanh dia chi). Dong cua so "May chu HMI" de tat may chu.
cd /d "%~dp0"
start "May chu HMI" cmd /k python -m http.server 8000 --bind 127.0.0.1
timeout /t 2 /nobreak >nul

rem ?v=... doi moi lan mo de trinh duyet khong dung ban giao dien cu trong cache
set "URL=http://localhost:8000/GiaoDien_FK_IK.html?v=%RANDOM%%RANDOM%"
set "CHROME=%ProgramFiles%\Google\Chrome\Application\chrome.exe"
set "EDGE=%ProgramFiles(x86)%\Microsoft\Edge\Application\msedge.exe"
set "PROFILE=%LOCALAPPDATA%\CanhTay_HMI"

if exist "%CHROME%" set "BROWSER=%CHROME%"
if not defined BROWSER if exist "%EDGE%" set "BROWSER=%EDGE%"
if not defined BROWSER (
  echo Khong tim thay Chrome hoac Edge.
  pause
  exit /b 1
)

rem Profile rieng de giu quyen truy cap cong COM giua cac lan mo
start "" "%BROWSER%" --app=%URL% --window-size=1920,1080 --user-data-dir="%PROFILE%"
