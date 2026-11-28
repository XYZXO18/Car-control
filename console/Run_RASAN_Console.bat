@echo off
rem Starts the RASAN console from the Python files (no build needed).
rem First time only: installs the three packages it uses.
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
    pause
    exit /b 1
)
if not exist .venv_%PYV% (
    py -%PYV% -m venv .venv_%PYV% || goto :fail
    call .venv_%PYV%\Scripts\activate.bat
    python -m pip install --upgrade pip
    python -m pip install -r requirements.txt || goto :fail
) else (
    call .venv_%PYV%\Scripts\activate.bat
)
python rasan_console.py %*
goto :end
:fail
echo.
echo Setup failed - see the messages above.
pause
exit /b 1
:end
endlocal
