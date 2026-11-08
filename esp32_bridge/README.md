# ESP32 bridge - build and flash on Windows

This machine uses ESP-IDF 5.5.1 from `C:\Espressif\frameworks\esp-idf-v5.5.1`
and Python from `C:\Espressif\python_env\idf5.5_py3.13_env`.
The project target is `esp32`; the USB CH340 serial port is `COM17`.
The existing `sdkconfig` was originally generated with ESP-IDF 5.4.1;
ESP-IDF updates it when configuring the project with 5.5.1.

Run these commands in PowerShell or Command Prompt:

```powershell
cd D:\Project\self-balacing-robot\esp32_bridge
.\idf.bat build
.\idf.bat flash
.\idf.bat monitor
```

Build, flash and monitor in one command: `.\idf.bat flash monitor`.
Exit the serial monitor with **Ctrl+]** before flashing again.
For a different serial port: `.\idf.bat -p COM7 flash`.
For project configuration: `.\idf.bat menuconfig`.

`idf.bat` activates ESP-IDF for its own process, so no global PATH changes,
PowerShell execution policy changes or separate Python installation are needed.
To use another installation, set `IDF_PATH`, `IDF_TOOLS_PATH` and
`IDF_PYTHON_ENV_PATH` before invoking it.

When opening the repository root in VS Code, **Ctrl+Shift+B** runs the ESP32
build task. **Terminal > Run Task** also provides Flash COM17 and Monitor COM17.
When opening only `esp32_bridge`, use its terminal commands above.

Before using the wireless bridge, check the Wi-Fi settings and dashboard IP
in `main/inc/app_config.h`, then build and flash again.

If COM17 cannot be opened, reconnect the board and check its port in Windows
Device Manager. Close other serial monitors. If flashing stays at
`Connecting...`, hold BOOT, briefly press EN, and release BOOT once writing starts.
If the USB connection is unstable, try `.\idf.bat -b 115200 flash`.

Official workflow: [ESP-IDF getting started](https://docs.espressif.com/projects/esp-idf/en/v5.5.1/esp32/get-started/index.html).
