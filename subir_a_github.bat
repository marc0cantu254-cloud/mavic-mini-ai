@echo off
title Subir MavicMini AI a GitHub (Compilador iOS en la Nube)
cd /d "%~dp0"
set "GIT_EXE=%LOCALAPPDATA%\Programs\MinGit\cmd\git.exe"

if not exist "%GIT_EXE%" (
    set "GIT_EXE=git"
)

echo ============================================================
echo   SUBIR MAVIC MINI AI A GITHUB PARA COMPILAR EL .IPA (iOS)
echo ============================================================
echo.
echo 1. Entra a https://github.com/new y crea un repositorio vacio (ej. mavic-mini-ai)
echo 2. Copia la URL HTTPS de tu repositorio (ej. https://github.com/TU_USUARIO/mavic-mini-ai.git)
echo.
set /p REPO_URL="Pega aqui la URL de tu repositorio de GitHub y presiona ENTER: "

if "%REPO_URL%"=="" (
    echo No ingresaste ninguna URL. Saliendo...
    pause
    exit /b 1
)

"%GIT_EXE%" remote remove origin 2>nul
"%GIT_EXE%" remote add origin "%REPO_URL%"
"%GIT_EXE%" branch -M main
echo.
echo Subiendo los 35 archivos y modelos entrenados a GitHub...
"%GIT_EXE%" push -u origin main

echo.
echo ============================================================
echo LISTO! Ahora abre la pestana "Actions" en tu repositorio de GitHub
echo para ver como la Mac virtual compila y te entrega el archivo .ipa!
echo ============================================================
pause
