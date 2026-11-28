@echo off
title Subir MavicMini AI a GitHub (marc0cantu254-cloud/mavic-mini-ai)
cd /d "%~dp0"
set "PATH=%LOCALAPPDATA%\Programs\MinGit\cmd;%LOCALAPPDATA%\Programs\MinGit\mingw64\bin;%PATH%"

echo ============================================================
echo   SUBIENDO PROYECTO A:
echo   https://github.com/marc0cantu254-cloud/mavic-mini-ai.git
echo ============================================================
echo.

git config credential.helper manager
git remote set-url origin "https://github.com/marc0cantu254-cloud/mavic-mini-ai.git" 2>nul
git push -u origin main

echo.
echo ============================================================
echo LISTO! Abre https://github.com/marc0cantu254-cloud/mavic-mini-ai/actions
echo ============================================================
pause
