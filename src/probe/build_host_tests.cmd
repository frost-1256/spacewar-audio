@echo off
rem Builds and runs the host tests. Never touches device hardware.
rem   build_host_tests.cmd            all ten, one after the other
rem   build_host_tests.cmd NAME       one of epii2c_tfa_test, q6apr_test, tfa9873_test, tlmm_i2c_test, probe_flow_test,
rem                                   wavert_engine_test, portcls_glue_test, protect_test, mic_probe_test, duplex_capture_test
rem   build_host_tests.cmd NAME PART  only the tests of NAME whose name contains PART (probe_flow_test, wavert_engine_test, protect_test, mic_probe_test, duplex_capture_test)
rem Each test has its own output directory, so several can run at the same time.
rem Set TFA_CNT to a copy of the stock tfa98xx.cnt if it is not in ..\stock-rom: tfa9873_test compares
rem the amplifier module with it.
setlocal
if not defined EWDK set "EWDK=H:"
call "%EWDK%\BuildEnv\SetupBuildEnv.cmd" amd64 >nul 2>&1
@echo off
set "KIT=%EWDK%\Program Files\Windows Kits\10"
set "INCLUDE=%INCLUDE%;%KIT%\Include\10.0.28000.0\ucrt;%KIT%\Include\10.0.28000.0\um;%KIT%\Include\10.0.28000.0\shared"
set "LIB=%LIB%;%KIT%\Lib\10.0.28000.0\ucrt\x64;%KIT%\Lib\10.0.28000.0\um\x64"
for %%D in ("%~dp0..\..") do set "ROOT=%%~fD"
if not defined TFA_CNT set "TFA_CNT=%ROOT%\..\stock-rom\vx\firmware\tfa98xx.cnt"
if not exist "%TFA_CNT%" set "TFA_CNT="
set "TESTS=%~1"
set "PART=%~2"
if not defined TESTS set "TESTS=epii2c_tfa_test q6apr_test tfa9873_test tlmm_i2c_test probe_flow_test wavert_engine_test portcls_glue_test protect_test mic_probe_test duplex_capture_test headset_test voice_test soc_profile_test"
for %%T in (%TESTS%) do call :run %%T || exit /b 1
echo HOST_TESTS_OK: %TESTS%
exit /b 0

:run
set "SOURCE=%ROOT%\tests\%1.cxx"
if "%1"=="probe_flow_test" set "SOURCE=%~dp0probe_flow_test.cxx"
set "ARGUMENT="
if not "%PART%"=="" set "ARGUMENT="%PART%""
if "%1"=="tfa9873_test" if defined TFA_CNT set "ARGUMENT="%TFA_CNT%""
set "OUT=%ROOT%\build\test\%1"
if not exist "%OUT%" mkdir "%OUT%"
echo === %1 ===
if "%1"=="portcls_glue_test" goto :glue
if "%1"=="headset_test" goto :headset
if "%1"=="voice_test" goto :voice
cl /nologo /EHsc /W4 /WX /O2 /std:c++17 /utf-8 /Fo"%OUT%\\" /Fd"%OUT%\\" /Fe"%OUT%\%1.exe" "%SOURCE%" || exit /b 1
"%OUT%\%1.exe" %ARGUMENT% || exit /b 1
exit /b 0

:headset
cl /nologo /EHsc /W4 /WX /O2 /Zi /fsanitize=address /std:c++17 /utf-8 /Fo"%OUT%\\" /Fd"%OUT%\\" /Fe"%OUT%\%1.exe" "%SOURCE%" "%ROOT%\src\epi_q6apr.cxx" || exit /b 1
"%OUT%\%1.exe" %ARGUMENT% || exit /b 1
exit /b 0

:voice
cl /nologo /EHsc /W4 /WX /O2 /std:c++17 /utf-8 /Fo"%OUT%\\" /Fd"%OUT%\\" /Fe"%OUT%\%1.exe" "%SOURCE%" "%ROOT%\src\epi_q6apr.cxx" "%ROOT%\src\epi_q6voice.cxx" || exit /b 1
"%OUT%\%1.exe" %ARGUMENT% || exit /b 1
exit /b 0

rem The driver itself with the kernel headers, but for x64 and with stubs below it.
:glue
set "KM=%KIT%\Include\10.0.28000.0"
set "GLUE=/nologo /c /MP /W4 /WX /O2 /Zi /std:c++17 /permissive- /utf-8 /external:W0 /D_AMD64_ /DAMD64 /D_WIN64 /D_WIN32_WINNT=0x0A00 /DNTDDI_VERSION=0x0A00000C /DPOOL_ZERO_DOWN_LEVEL_SUPPORT=0 /D_KERNEL_MODE /DEPI_AUDIO_HOST_GLUE /D_DataSynchronizationBarrier=_mm_mfence"
setlocal
set "INCLUDE="
cl %GLUE% /GS- /X /external:I "%KM%\km" /external:I "%KM%\km\crt" /external:I "%KM%\shared" /external:I "%VCToolsInstallDir%include" /Fo"%OUT%\\" /Fd"%OUT%\glue.pdb" ^
 "%ROOT%\src\driver\driver.cxx" "%ROOT%\src\driver\wave.cxx" "%ROOT%\src\driver\topology.cxx" "%ROOT%\src\epi_audio_device.cxx" ^
 "%ROOT%\src\epi_audio_engine.cxx" "%ROOT%\src\epi_capture_engine.cxx" "%ROOT%\src\epi_stream_client.cxx" ^
 "%ROOT%\src\epi_speaker_hw.cxx" "%ROOT%\src\epi_mic_hw.cxx" "%ROOT%\src\epi_headset_hw.cxx" "%ROOT%\src\epi_voice_hw.cxx" "%ROOT%\src\epi_apr_hub.cxx" "%ROOT%\src\epi_glink.cxx" "%ROOT%\src\epi_q6apr.cxx" "%ROOT%\src\epi_q6voice.cxx" ^
 "%ROOT%\src\epi_tfa9873.cxx" "%SOURCE%" || exit /b 1
endlocal
cl /nologo /c /EHsc /W4 /WX /O2 /MT /std:c++17 /Fo"%OUT%\\" "%ROOT%\tests\portcls_stubs.cxx" || exit /b 1
rem LNK4217: the driver imports what the stubs define in the same image.
link /nologo /WX /IGNORE:4217,4286 /DEBUG /SUBSYSTEM:CONSOLE /OUT:"%OUT%\%1.exe" "%OUT%\*.obj" "%KIT%\Lib\10.0.28000.0\km\x64\stdunk.lib" libcmt.lib || exit /b 1
"%OUT%\%1.exe" || exit /b 1
exit /b 0
