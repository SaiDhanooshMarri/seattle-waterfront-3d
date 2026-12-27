@echo off
title Seattle waterfront
cd /d "%~dp0"
where node >nul 2>nul || (echo Node.js is needed to open this scene. & pause & exit /b 1)
node tools\serve.mjs
pause
