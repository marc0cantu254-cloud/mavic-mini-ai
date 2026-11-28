@echo off
title Simulador Tactico IA - DJI Mavic Mini 1
cd /d "%~dp0"

if exist ".venv\Scripts\python.exe" (
    echo Iniciando Simulador Tactico con entorno virtual...
    ".venv\Scripts\python.exe" simulador_cabina_mavic.py --source auto
) else (
    echo Iniciando Simulador Tactico con Python del sistema...
    "%LOCALAPPDATA%\Programs\Python\Python312\python.exe" simulador_cabina_mavic.py --source auto
)
pause
