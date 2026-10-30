@echo off
setlocal EnableExtensions
cd /d "%~dp0"
title Arco - Diagnostico
 echo ==================================================
echo Arco - diagnostico de instalacao e compilacao
echo ==================================================
echo Pasta: %CD%
echo.
echo [1] Python Launcher
where py
if errorlevel 1 echo NAO ENCONTRADO: instale Python x64 com Python Launcher (py).
echo.
echo Versoes Python visiveis para o launcher:
py -0p 2>nul
 echo.
echo [2] Ambiente virtual do MediaPipe
if exist "tools\ai\.venv\Scripts\python.exe" (
  "tools\ai\.venv\Scripts\python.exe" --version
  "tools\ai\.venv\Scripts\python.exe" -c "import mediapipe as mp, numpy as np; print('MediaPipe', mp.__version__); print('NumPy', np.__version__); print('Hands API:', hasattr(mp, 'solutions') and hasattr(mp.solutions, 'hands'))"
  if errorlevel 1 echo ERRO: ambiente existe, mas MediaPipe nao importou corretamente.
) else (
  echo NAO ENCONTRADO: tools\ai\.venv\Scripts\python.exe
  echo Execute INSTALAR-IA.bat primeiro.
)
echo.
echo [3] Kinect SDK 1.8
if exist "%ProgramFiles%\Microsoft SDKs\Kinect\v1.8\Assemblies\Microsoft.Kinect.dll" (
  echo ENCONTRADO: "%ProgramFiles%\Microsoft SDKs\Kinect\v1.8\Assemblies\Microsoft.Kinect.dll"
) else (
  echo NAO ENCONTRADO no caminho padrao do Kinect SDK v1.8.
  echo Confira o SDK 1.8 e o HintPath no KinectAirMouse.csproj.
)
echo.
echo [4] Executavel compilado
if exist "kinect-src\KinectAirMouse\bin\Debug\net48\KinectAirMouse.exe" echo ENCONTRADO: bin\Debug\net48\KinectAirMouse.exe
if exist "kinect-src\KinectAirMouse\bin\x86\Debug\net48\KinectAirMouse.exe" echo ENCONTRADO: bin\x86\Debug\net48\KinectAirMouse.exe
if not exist "kinect-src\KinectAirMouse\bin\Debug\net48\KinectAirMouse.exe" if not exist "kinect-src\KinectAirMouse\bin\x86\Debug\net48\KinectAirMouse.exe" echo NAO ENCONTRADO: isso nao identifica a causa. Rebuild Solution e leia a Lista de Erros do Visual Studio.
echo.
echo IMPORTANTE:
echo - Para instalar a IA, execute INSTALAR-IA.bat; a janela separada ficara aberta.
echo - Para criar o EXE, abra kinect-src\KinectAirMouse.sln e use Build ^> Rebuild Solution.
echo - Se falhar, copie a primeira mensagem vermelha da Lista de Erros/Output.
echo.
pause
