@echo off
setlocal EnableExtensions
cd /d "%~dp0"
title Arco - Instalador MediaPipe
for %%I in ("%~dp0..\..") do set "ARCO_ROOT=%%~fI"
if not defined ARCO_INSTALL_LOG set "ARCO_INSTALL_LOG=%ARCO_ROOT%\instalacao-ia.log"
set "ARCO_PIP_LOG=%ARCO_ROOT%\instalacao-pip.log"
set "VENV_PYTHON=%CD%\.venv\Scripts\python.exe"

echo ==================================================
echo Arco - instalador do rastreamento de mao por IA
echo Pasta do instalador: %CD%
echo Este processo baixa pacotes Python; internet e necessaria.
echo Log principal: "%ARCO_INSTALL_LOG%"
echo Log detalhado do pip: "%ARCO_PIP_LOG%"
echo ==================================================
echo.
>>"%ARCO_INSTALL_LOG%" echo.
>>"%ARCO_INSTALL_LOG%" echo [Instalador IA] Inicio: %DATE% %TIME%
>>"%ARCO_INSTALL_LOG%" echo Pasta AI: %CD%

where py >nul 2>nul
if errorlevel 1 goto no_launcher

echo Procurando Python 3.11...
py -3.11 --version >nul 2>nul
if not errorlevel 1 goto use311

echo Python 3.11 nao encontrado. Procurando Python 3.12...
py -3.12 --version >nul 2>nul
if not errorlevel 1 goto use312
goto no_supported_python

:use311
set "PYTHON_CMD=py -3.11"
set "PYTHON_VERSION=3.11"
goto python_selected

:use312
set "PYTHON_CMD=py -3.12"
set "PYTHON_VERSION=3.12"
goto python_selected

:python_selected
echo Usando Python %PYTHON_VERSION%:
%PYTHON_CMD% --version
>>"%ARCO_INSTALL_LOG%" echo Python selecionado: %PYTHON_VERSION%

if exist "%VENV_PYTHON%" goto venv_ready
echo Criando ambiente virtual em "%CD%\.venv"...
>>"%ARCO_INSTALL_LOG%" echo Criando ambiente virtual com Python %PYTHON_VERSION%.
%PYTHON_CMD% -m venv "%CD%\.venv"
if errorlevel 1 goto venv_failed

:venv_ready
if not exist "%VENV_PYTHON%" goto venv_missing
echo Ambiente virtual encontrado.
"%VENV_PYTHON%" --version
if errorlevel 1 goto venv_broken

where /q curl.exe
if not errorlevel 1 goto network_hint_done
echo Aviso: curl nao foi encontrado; pip tentara usar a conexao normalmente.
:network_hint_done

echo.
echo Etapa 1/3: atualizando pip...
>>"%ARCO_INSTALL_LOG%" echo Etapa 1: atualizando pip.
"%VENV_PYTHON%" -m pip --log "%ARCO_PIP_LOG%" install --disable-pip-version-check --upgrade pip
if errorlevel 1 goto pip_failed

echo.
echo Etapa 2/3: instalando MediaPipe e dependencias...
>>"%ARCO_INSTALL_LOG%" echo Etapa 2: instalando requirements.txt.
"%VENV_PYTHON%" -m pip --log "%ARCO_PIP_LOG%" install --disable-pip-version-check -r "%CD%\requirements.txt"
if errorlevel 1 goto requirements_failed

echo.
echo Etapa 3/3: verificando MediaPipe...
>>"%ARCO_INSTALL_LOG%" echo Etapa 3: validando imports.
"%VENV_PYTHON%" -c "import mediapipe as mp, numpy as np; print('MediaPipe', mp.__version__); print('NumPy', np.__version__); print('Hands API:', hasattr(mp, 'solutions') and hasattr(mp.solutions, 'hands'))"
if errorlevel 1 goto verify_failed

echo.
echo SUCESSO: IA instalada em "%CD%\.venv".
echo Feche e abra o Arco novamente.
>>"%ARCO_INSTALL_LOG%" echo SUCESSO: instalacao concluida em %DATE% %TIME%.
if defined ARCO_ROOT_LAUNCH exit /b 0
echo.
pause
exit /b 0

:no_launcher
echo ERRO: Python Launcher (py) nao encontrado.
echo Instale Python 3.11 x64 ou 3.12 x64 com o Python Launcher.
>>"%ARCO_INSTALL_LOG%" echo ERRO: Python Launcher py nao encontrado.
goto fail

:no_supported_python
echo ERRO: Python 3.11 ou 3.12 nao foi localizado pelo launcher.
echo Execute py -0p para listar as versoes instaladas.
>>"%ARCO_INSTALL_LOG%" echo ERRO: Python 3.11/3.12 nao encontrado.
goto fail

:venv_failed
echo ERRO: nao foi possivel criar o ambiente virtual.
>>"%ARCO_INSTALL_LOG%" echo ERRO: criacao do venv falhou.
goto fail

:venv_missing
echo ERRO: o ambiente virtual foi solicitado, mas python.exe nao apareceu.
>>"%ARCO_INSTALL_LOG%" echo ERRO: python.exe do venv ausente apos criacao.
goto fail

:venv_broken
echo ERRO: o Python do ambiente virtual nao conseguiu iniciar.
>>"%ARCO_INSTALL_LOG%" echo ERRO: Python do venv nao inicia.
goto fail

:pip_failed
echo ERRO: pip falhou ao atualizar. Veja instalacao-pip.log.
>>"%ARCO_INSTALL_LOG%" echo ERRO: pip upgrade falhou. Consulte instalacao-pip.log.
goto fail

:requirements_failed
echo ERRO: instalacao de dependencias falhou. Veja instalacao-pip.log.
>>"%ARCO_INSTALL_LOG%" echo ERRO: instalacao requirements falhou. Consulte instalacao-pip.log.
goto fail

:verify_failed
echo ERRO: MediaPipe foi instalado, mas o teste de importacao falhou.
>>"%ARCO_INSTALL_LOG%" echo ERRO: verificacao MediaPipe falhou.
goto fail

:fail
echo.
echo FALHA na instalacao. A janela ficara aberta para ler a mensagem.
echo Log: "%ARCO_INSTALL_LOG%"
echo Log detalhado do pip: "%ARCO_PIP_LOG%"
>>"%ARCO_INSTALL_LOG%" echo FALHA: codigo %ERRORLEVEL% em %DATE% %TIME%.
if defined ARCO_ROOT_LAUNCH exit /b 1
echo.
pause
exit /b 1
