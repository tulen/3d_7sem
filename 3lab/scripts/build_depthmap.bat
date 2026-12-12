@echo off
setlocal
cd /d "%~dp0.."
if not exist build mkdir build
call "C:\Program Files\Microsoft Visual Studio\2022\Community\Common7\Tools\VsDevCmd.bat" -arch=amd64
if errorlevel 1 exit /b 1
cl /nologo /EHsc /Zi /Fo:build\depthmap_vrml.obj /Fd:build\vc140.pdb src\depthmap_vrml.cpp opengl32.lib user32.lib gdi32.lib /Fe:build\depthmap_vrml.exe
exit /b %errorlevel%
