@echo off
rem Double-click this to start the game (FPGA board + Arduino + controller).
rem It just runs run_game.ps1, which sits next to it.
rem Windows blocks .ps1 scripts by default. "-ExecutionPolicy Bypass" allows this
rem one script for this one run only; it does not change any Windows setting.
powershell -ExecutionPolicy Bypass -File "%~dp0run_game.ps1"
echo.
pause
