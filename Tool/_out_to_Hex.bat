@echo off
setlocal
set "HEX=hex2000.exe"
if defined C2000_CGT set "HEX=%C2000_CGT%\bin\hex2000.exe"
if defined CG_TOOL_ROOT set "HEX=%CG_TOOL_ROOT%\bin\hex2000.exe"
if not "%~2"=="" set "HEX=%~2\bin\hex2000.exe"
"%HEX%" "%~1.out" -boot -sci8 -a -o "%~1.hex"
exit /b %errorlevel%
