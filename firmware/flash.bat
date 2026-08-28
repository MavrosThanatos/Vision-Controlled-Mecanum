@echo off
REM Compile and flash pico_rmp_car to the Pico W.
REM
REM Both the arduino-cli path and the serial port are defaults, not facts about
REM your machine. Override either from the environment:
REM
REM     set PICO_PORT=COM7
REM     set ARDUINO_CLI=D:\arduino-cli\arduino-cli.exe
REM     flash.bat

if not defined ARDUINO_CLI set "ARDUINO_CLI=C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
if not defined PICO_PORT set "PICO_PORT=COM5"

set FQBN=rp2040:rp2040:rpipicow
set SKETCH=%~dp0pico_rmp_car

if not exist "%ARDUINO_CLI%" goto :nocli

REM Wi-Fi credentials are compiled in, but they are NOT in a committed source
REM file. Regenerate the header from .env first, every time -- a stale credential
REM header reports BADAUTH, which looks exactly like a mistyped AP password and
REM sends you hunting on the Pi.
python "%~dp0gen_wifi_secrets.py" || goto :nosecrets

"%ARDUINO_CLI%" compile --fqbn %FQBN% "%SKETCH%" || goto :fail
"%ARDUINO_CLI%" upload -p %PICO_PORT% --fqbn %FQBN% "%SKETCH%" || goto :fail
echo.
echo Flashed %PICO_PORT%. Run monitor.bat to drive it.
pause
exit /b 0

:nocli
echo.
echo arduino-cli NOT FOUND at:
echo   %ARDUINO_CLI%
echo Set ARDUINO_CLI to its full path, or install the Arduino IDE, which ships it.
pause
exit /b 1

:nosecrets
echo.
echo COULD NOT GENERATE Wi-Fi CREDENTIALS.
echo Copy .env.example to .env in the repo root and fill it in.
pause
exit /b 1

:fail
echo.
echo BUILD OR UPLOAD FAILED.
echo If the upload failed with "No drive to deploy", close monitor.bat -- it
echo holds %PICO_PORT% and blocks the 1200-baud bootloader reset.
pause
exit /b 1
