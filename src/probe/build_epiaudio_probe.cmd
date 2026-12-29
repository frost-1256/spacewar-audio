@echo off
rem Builds and test-signs EpiAudioProbe.sys and builds epiaudioprobe.exe (both ARM64).
rem Output: build\ of this repository. Set EWDK to the EWDK drive if it is not H:.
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
set "SRC=%~dp0"
set "AUDIO=%~dp0.."
for %%D in ("%~dp0..\..") do set "OUT=%%~fD\build"
set "OBJ=%OUT%\obj"
if not exist "%OBJ%\sys" mkdir "%OBJ%\sys"
if not exist "%OBJ%\exe" mkdir "%OBJ%\exe"

rem /forceInterlockedFunctions-: the out-of-line atomics live in the user-mode CRT.
rem /external: our code builds with /W4 /WX, the kit headers do not take part.
set "COMMON=/nologo /c /W4 /WX /O2 /GS /Gy /Zi /utf-8 /std:c++17 /permissive- /Zc:threadSafeInit- /external:W0"

echo [1/4] EpiAudioProbe.sys: compile
"%BIN%\cl.exe" %COMMON% /kernel /forceInterlockedFunctions- /D_ARM64_ /DARM64 /D_WIN64 /D_WIN32_WINNT=0x0A00 /DWINVER=0x0A00 /DNTDDI_VERSION=0x0A00000C ^
 /DPOOL_ZERO_DOWN_LEVEL_SUPPORT=0 /DDEPRECATE_DDK_FUNCTIONS=1 ^
 /external:I "%KIT%\Include\%VER%\km" /external:I "%KIT%\Include\%VER%\km\crt" /external:I "%KIT%\Include\%VER%\shared" ^
 /external:I "%VC%\include" ^
 /Fo"%OBJ%\sys\\" /Fd"%OBJ%\sys\EpiAudioProbe_cl.pdb" ^
 "%SRC%epi_audio_probe.cxx" "%AUDIO%\epi_glink.cxx" "%AUDIO%\epi_q6apr.cxx" "%AUDIO%\epi_tfa9873.cxx" || exit /b 1

echo [2/4] EpiAudioProbe.sys: link
"%BIN%\link.exe" /NOLOGO /WX /MACHINE:ARM64 /DRIVER /SUBSYSTEM:NATIVE,10.00 /VERSION:10.0 /OSVERSION:10.0 /ENTRY:DriverEntry ^
 /INTEGRITYCHECK /NODEFAULTLIB /INCREMENTAL:NO /OPT:REF /OPT:ICF /DYNAMICBASE /NXCOMPAT /RELEASE /DEBUG ^
 /PDB:"%OUT%\EpiAudioProbe.pdb" /OUT:"%OUT%\EpiAudioProbe.sys" /LIBPATH:"%KIT%\Lib\%VER%\km\arm64" ^
 "%OBJ%\sys\epi_audio_probe.obj" "%OBJ%\sys\epi_glink.obj" "%OBJ%\sys\epi_q6apr.obj" "%OBJ%\sys\epi_tfa9873.obj" ^
 ntoskrnl.lib hal.lib wdmsec.lib "%KIT%\Lib\%VER%\um\arm64\arm64rt.lib" BufferOverflowFastFailK.lib || exit /b 1

echo [3/4] EpiAudioProbe.sys: sign
"%SIGNTOOL%" sign /fd SHA256 /s My /sha1 %CERT% "%OUT%\EpiAudioProbe.sys" || exit /b 1

echo [4/4] epiaudioprobe.exe
"%BIN%\cl.exe" %COMMON% /EHsc /MT /D_CRT_SECURE_NO_WARNINGS ^
 /external:I "%VC%\include" /external:I "%KIT%\Include\%VER%\ucrt" /external:I "%KIT%\Include\%VER%\shared" ^
 /external:I "%KIT%\Include\%VER%\um" /Fo"%OBJ%\exe\\" /Fd"%OBJ%\exe\epiaudioprobe_cl.pdb" "%SRC%epiaudioprobe_cli.cpp" || exit /b 1
"%BIN%\link.exe" /NOLOGO /WX /MACHINE:ARM64 /SUBSYSTEM:CONSOLE /INCREMENTAL:NO /OPT:REF /OPT:ICF /DEBUG ^
 /PDB:"%OUT%\epiaudioprobe_cli.pdb" /OUT:"%OUT%\epiaudioprobe.exe" ^
 /LIBPATH:"%VC%\lib\arm64" /LIBPATH:"%KIT%\Lib\%VER%\ucrt\arm64" /LIBPATH:"%KIT%\Lib\%VER%\um\arm64" ^
 "%OBJ%\exe\epiaudioprobe_cli.obj" kernel32.lib || exit /b 1

echo BUILD_OK
