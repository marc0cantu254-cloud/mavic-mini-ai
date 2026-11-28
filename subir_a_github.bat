@echo off
title Subir MavicMini AI a GitHub (marc0cantu254-cloud/mavic-mini-ai)
cd /d "%~dp0"
set "GIT_EXE=%LOCALAPPDATA%\Programs\MinGit\cmd\git.exe"

echo ============================================================
echo   SUBIENDO PROYECTO A:
echo   https://github.com/marc0cantu254-cloud/mavic-mini-ai.git
echo ============================================================
echo.
echo Si se abre una ventana de GitHub, haz clic en "Sign in with your browser"
echo para autorizar la subida.
echo.

"%GIT_EXE%" config credential.helper manager
"%GIT_EXE%" remote set-url origin "https://github.com/marc0cantu254-cloud/mavic-mini-ai.git" 2>nul
"%GIT_EXE%" push -u origin main

echo.
echo ============================================================
echo LISTO! Abre https://github.com/marc0cantu254-cloud/mavic-mini-ai/actions
echo para ver como la Mac virtual compila tu archivo .ipa!
echo ============================================================
pause
