@echo off
setlocal EnableExtensions
call "%~dp0INSTALAR-IA.bat"
set "RESULT=%ERRORLEVEL%"
exit /b %RESULT%
