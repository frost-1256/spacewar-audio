@echo off
rem Builds and test-signs the audio driver package (ARM64): EpiAudio.sys, EpiAudio.inf, epiaudio.cat.
rem Output: build\driver of this repository. Set EWDK to the EWDK drive if it is not H:.
rem   build_epiaudio.cmd analyze     also runs the code analysis of the compiler (warnings only)
setlocal
if not defined EWDK set "EWDK=H:"
set "KIT=%EWDK%\Program Files\Windows Kits\10"
set "VER=10.0.28000.0"
if not defined CERT (
  echo Set CERT to the test-signing certificate SHA-1 thumbprint.
  exit /b 1
)
set "VC="
for /d %%D in ("%EWDK%\Program Files\Microsoft Visual Studio\18\BuildTools\VC\Tools\MSVC\*") do set "VC=%%D"
if not defined VC (
  echo MSVC not found on %EWDK%
  exit /b 1
)
set "CL=" & set "_CL_=" & set "LINK=" & set "_LINK_=" & set "INCLUDE=" & set "LIB="
set "BIN=%VC%\bin\Hostx64\arm64"
set "PATH=%VC%\bin\Hostx64\x64;%PATH%"
set "SIGNTOOL=%KIT%\bin\%VER%\x64\signtool.exe"
set "INF2CAT=%KIT%\bin\%VER%\x86\inf2cat.exe"
set "INFVERIF=%KIT%\Tools\%VER%\x64\infverif.exe"
set "SRC=%~dp0"
set "AUDIO=%~dp0.."
for %%D in ("%~dp0..\..") do set "ROOT=%%~fD"
set "OUT=%ROOT%\build\driver"
set "OBJ=%ROOT%\build\obj\driver"
rem inf2cat takes every file of a directory, so the package gets its own.
set "PKG=%OBJ%\package"
if not exist "%OUT%" mkdir "%OUT%"
if not exist "%PKG%" mkdir "%PKG%"
del /q "%PKG%\*" "%OUT%\EpiAudio.sys" "%OUT%\EpiAudio.inf" "%OUT%\epiaudio.cat" >nul 2>&1

rem /forceInterlockedFunctions-: the out-of-line atomics live in the user-mode CRT.
rem /external: our code builds with /W4 /WX, the kit headers do not take part.
set "FLAGS=/nologo /c /W4 /WX /O2 /GS /Gy /Zi /utf-8 /std:c++17 /permissive- /Zc:threadSafeInit- /external:W0"
if /i "%~1"=="analyze" set "FLAGS=%FLAGS% /analyze /analyze:WX- /analyze:external-"

echo [1/5] compile
"%BIN%\cl.exe" %FLAGS% /MP /kernel /forceInterlockedFunctions- /D_ARM64_ /DARM64 /D_WIN64 /D_WIN32_WINNT=0x0A00 /DWINVER=0x0A00 /DNTDDI_VERSION=0x0A00000C ^
 /DPOOL_ZERO_DOWN_LEVEL_SUPPORT=0 /DDEPRECATE_DDK_FUNCTIONS=1 ^
 /external:I "%KIT%\Include\%VER%\km" /external:I "%KIT%\Include\%VER%\km\crt" /external:I "%KIT%\Include\%VER%\shared" ^
 /external:I "%VC%\include" ^
 /Fo"%OBJ%\\" /Fd"%OBJ%\EpiAudio_cl.pdb" ^
 "%SRC%driver.cxx" "%SRC%wave.cxx" "%SRC%topology.cxx" ^
 "%AUDIO%\epi_audio_device.cxx" "%AUDIO%\epi_audio_engine.cxx" "%AUDIO%\epi_capture_engine.cxx" "%AUDIO%\epi_stream_client.cxx" ^
 "%AUDIO%\epi_speaker_hw.cxx" "%AUDIO%\epi_mic_hw.cxx" "%AUDIO%\epi_headset_hw.cxx" "%AUDIO%\epi_voice_hw.cxx" "%AUDIO%\epi_apr_hub.cxx" ^
 "%AUDIO%\epi_glink.cxx" "%AUDIO%\epi_q6apr.cxx" "%AUDIO%\epi_q6voice.cxx" "%AUDIO%\epi_tfa9873.cxx" || exit /b 1

echo [2/5] link
"%BIN%\link.exe" /NOLOGO /WX /MACHINE:ARM64 /DRIVER /SUBSYSTEM:NATIVE,10.00 /VERSION:10.0 /OSVERSION:10.0 /ENTRY:DriverEntry ^
 /INTEGRITYCHECK /NODEFAULTLIB /INCREMENTAL:NO /OPT:REF /OPT:ICF /DYNAMICBASE /NXCOMPAT /RELEASE /DEBUG ^
 /PDB:"%OUT%\EpiAudio.pdb" /OUT:"%PKG%\EpiAudio.sys" /LIBPATH:"%KIT%\Lib\%VER%\km\arm64" ^
 "%OBJ%\driver.obj" "%OBJ%\wave.obj" "%OBJ%\topology.obj" "%OBJ%\epi_audio_device.obj" "%OBJ%\epi_audio_engine.obj" ^
 "%OBJ%\epi_capture_engine.obj" "%OBJ%\epi_stream_client.obj" "%OBJ%\epi_speaker_hw.obj" "%OBJ%\epi_mic_hw.obj" "%OBJ%\epi_headset_hw.obj" "%OBJ%\epi_voice_hw.obj" ^
 "%OBJ%\epi_apr_hub.obj" "%OBJ%\epi_glink.obj" "%OBJ%\epi_q6apr.obj" "%OBJ%\epi_q6voice.obj" "%OBJ%\epi_tfa9873.obj" ^
 portcls.lib stdunk.lib ntoskrnl.lib hal.lib wdmsec.lib "%KIT%\Lib\%VER%\um\arm64\arm64rt.lib" BufferOverflowFastFailK.lib || exit /b 1

echo [3/5] sign EpiAudio.sys, check EpiAudio.inf
"%SIGNTOOL%" sign /fd SHA256 /s My /sha1 %CERT% "%PKG%\EpiAudio.sys" || exit /b 1
copy /y "%SRC%EpiAudio.inf" "%PKG%\EpiAudio.inf" >nul || exit /b 1
"%INFVERIF%" /w /v "%PKG%\EpiAudio.inf" || exit /b 1

echo [4/5] catalog
rem The catalog holds the hash of the signed file. This inf2cat has no newer ARM64 name than 10_GE_ARM64 (24H2).
"%INF2CAT%" /driver:"%PKG%" /os:10_RS3_ARM64,10_VB_ARM64,10_CO_ARM64,10_NI_ARM64,10_GE_ARM64 /uselocaltime || exit /b 1
"%SIGNTOOL%" sign /fd SHA256 /s My /sha1 %CERT% "%PKG%\epiaudio.cat" || exit /b 1

echo [5/5] copy
copy /y "%PKG%\*" "%OUT%\" >nul || exit /b 1
echo BUILD_OK
