@echo off
setlocal
cd /d "%~dp0"

set "MATLAB_EXE=%ProgramFiles%\MATLAB\R2023b\bin\matlab.exe"

if exist "%MATLAB_EXE%" goto launch

for /f "delims=" %%I in ('where matlab.exe 2^>nul') do (
    set "MATLAB_EXE=%%I"
    goto launch
)

echo MATLAB installation not found.
echo Please open MATLAB and use openProject manually.
pause
exit /b 1

:launch
start "" "%MATLAB_EXE%" -sd "%CD%" -r "openProject(pwd); commandwindow;"
