@echo off
REM Serial console for the Pico. Needs a real terminal window -- the arduino-cli
REM monitor reads raw keystrokes and exits immediately without a TTY. Double-click
REM this file, or run it from a normal cmd/Windows Terminal window.
REM
REM Same two overrides as flash.bat:
REM
REM     set PICO_PORT=COM7
REM     set ARDUINO_CLI=D:\arduino-cli\arduino-cli.exe

if not defined ARDUINO_CLI set "ARDUINO_CLI=C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
if not defined PICO_PORT set "PICO_PORT=COM5"

if not exist "%ARDUINO_CLI%" goto :nocli

echo Connecting to %PICO_PORT% ... press Ctrl-C to quit.
echo.
"%ARDUINO_CLI%" monitor -p %PICO_PORT% -c baudrate=115200
pause
exit /b 0

:nocli
echo.
echo arduino-cli NOT FOUND at:
echo   %ARDUINO_CLI%
echo Set ARDUINO_CLI to its full path, or install the Arduino IDE, which ships it.
pause
exit /b 1
