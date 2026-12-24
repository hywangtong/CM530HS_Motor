@echo off
setlocal
REM Tool selection, highest priority first: argument 2, CG_TOOL_ROOT, C2000_CGT, PATH.
REM HEX holds the converter command. Later assignments override this PATH lookup.
set "HEX=hex2000.exe"
if defined C2000_CGT set "HEX=%C2000_CGT%\bin\hex2000.exe"
if defined CG_TOOL_ROOT set "HEX=%CG_TOOL_ROOT%\bin\hex2000.exe"
if not "%~2"=="" set "HEX=%~2\bin\hex2000.exe"
REM Argument 1 is the path without an extension. Preserve the converter exit code for CCS.
"%HEX%" "%~1.out" -boot -sci8 -a -o "%~1.hex"
exit /b %errorlevel%
