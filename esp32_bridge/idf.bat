@echo off
setlocal
rem Reuse the installed ESP-IDF without changing the global PATH.
if not defined IDF_PATH set "IDF_PATH=C:\Espressif\frameworks\esp-idf-v5.5.1"
if not defined IDF_TOOLS_PATH set "IDF_TOOLS_PATH=C:\Espressif"
if not defined IDF_PYTHON_ENV_PATH set "IDF_PYTHON_ENV_PATH=%IDF_TOOLS_PATH%\python_env\idf5.5_py3.13_env"
if not exist "%IDF_PATH%\tools\idf.py" (
    echo ERROR: ESP-IDF not found at "%IDF_PATH%".
    exit /b 1
)
if not exist "%IDF_PYTHON_ENV_PATH%\Scripts\python.exe" (
    echo ERROR: Python not found at "%IDF_PYTHON_ENV_PATH%".
    exit /b 1
)
set "PATH=%IDF_PYTHON_ENV_PATH%\Scripts;%PATH%"
set "PYTHONNOUSERSITE=1"
set "PYTHONPATH="
set "PYTHONHOME="
call "%IDF_PATH%\export.bat"
if errorlevel 1 exit /b 1
cd /d "%~dp0"
if "%~1"=="" (
    echo Usage: idf.bat build ^| flash ^| monitor ^| flash monitor ^| menuconfig
    echo Default serial port: COM17. Override with: idf.bat -p COMx flash
    exit /b 0
)
python "%IDF_PATH%\tools\idf.py" -p COM17 %*
exit /b %errorlevel%
