@echo off
rem Builds ONE file, dist\RASAN_Console.exe, from rasan_console.py + base_station.py + the web folder.
rem Run it on Windows, in this folder.  Give people only dist\RASAN_Console.exe.
rem Needs Python 3.10 - 3.13 (pygame has no packages for 3.14 yet).
setlocal
cd /d "%~dp0"

set PYV=
for %%V in (3.13 3.12 3.11 3.10) do (
    if not defined PYV (
        py -%%V -c "import sys" >nul 2>nul && set PYV=%%V
    )
)
if not defined PYV (
    echo No Python 3.10 - 3.13 found. Install Python 3.12 from python.org ^(tick "py launcher"^).
    goto :fail
)
echo Using Python %PYV%

set ENVDIR=.build_env_%PYV%
if not exist %ENVDIR% (
    py -%PYV% -m venv %ENVDIR% || goto :fail
)
call %ENVDIR%\Scripts\activate.bat || goto :fail
python -m pip install --upgrade pip
python -m pip install -r requirements.txt pyinstaller || goto :fail

rem The console window stays visible on purpose: closing it stops the program
rem (and sends the car a stop command first).
pyinstaller --noconfirm --clean --onefile --name RASAN_Console --add-data "web;web" --hidden-import serial.tools.list_ports rasan_console.py || goto :fail
echo.
echo Done: dist\RASAN_Console.exe
goto :end

:fail
echo.
echo Build failed - see the messages above.
pause
exit /b 1

:end
pause
endlocal
