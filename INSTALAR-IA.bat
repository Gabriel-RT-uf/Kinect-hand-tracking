@echo off
setlocal EnableExtensions
cd /d "%~dp0"
title Arco - Instalacao da IA
set "ARCO_INSTALL_LOG=%~dp0instalacao-ia.log"
>"%ARCO_INSTALL_LOG%" echo Arco - log de instalacao da IA
>>"%ARCO_INSTALL_LOG%" echo Inicio: %DATE% %TIME%

echo ==================================================
echo Arco - instalacao do rastreamento de mao por IA
echo Pasta do projeto: %CD%
echo ==================================================
echo.
>>"%ARCO_INSTALL_LOG%" echo Pasta do projeto: %CD%

if not exist "tools\ai\install-ai.bat" goto missing_installer
set "ARCO_ROOT_LAUNCH=1"
call "%~dp0tools\ai\install-ai.bat"
set "INSTALL_RESULT=%ERRORLEVEL%"
set "ARCO_ROOT_LAUNCH="
>>"%ARCO_INSTALL_LOG%" echo Fim: %DATE% %TIME% - codigo %INSTALL_RESULT%
echo.
if "%INSTALL_RESULT%"=="0" goto success
echo A instalacao terminou com erro codigo %INSTALL_RESULT%.
echo Consulte instalacao-ia.log e instalacao-pip.log na pasta do projeto.
goto finish

:success
echo Instalacao concluida. Agora abra a solucao no Visual Studio e compile.
echo Consulte instalacao-ia.log e instalacao-pip.log se precisar do diagnostico.
goto finish

:missing_installer
echo ERRO: nao encontrei "tools\ai\install-ai.bat".
echo Extraia o ZIP completo antes de executar o instalador.
>>"%ARCO_INSTALL_LOG%" echo ERRO: tools\ai\install-ai.bat ausente.
set "INSTALL_RESULT=2"

:finish
echo.
echo Esta janela ficara aberta para consulta.
pause
exit /b %INSTALL_RESULT%
