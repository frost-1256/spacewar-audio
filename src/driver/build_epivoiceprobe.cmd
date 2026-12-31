@echo off
rem Builds the standalone ARM64 Q6Voice CLI probe: build\epivoiceprobe.exe.
rem Set EWDK to the EWDK drive if it is not H:.
setlocal
if not defined EWDK set "EWDK=H:"
set "KIT=%EWDK%\Program Files\Windows Kits\10"
set "VER=10.0.28000.0"
set "VC="
for /d %%D in ("%EWDK%\Program Files\Microsoft Visual Studio\18\BuildTools\VC\Tools\MSVC\*") do set "VC=%%D"
if not defined VC (
  echo MSVC not found on %EWDK%
  exit /b 1
)
set "CL=" & set "_CL_=" & set "LINK=" & set "_LINK_=" & set "INCLUDE=" & set "LIB="
set "BIN=%VC%\bin\Hostx64\arm64"
set "PATH=%VC%\bin\Hostx64\x64;%PATH%"
set "SRC=%~dp0"
for %%D in ("%~dp0..\..") do set "OUT=%%~fD\build"
set "OBJ=%OUT%\obj\voice_cli"
if not exist "%OBJ%" mkdir "%OBJ%"

set "COMMON=/nologo /c /W4 /WX /O2 /GS /Gy /Zi /utf-8 /std:c++17 /permissive- /external:W0"

echo [1/2] compile epivoiceprobe.exe
"%BIN%\cl.exe" %COMMON% /EHsc /MT /D_CRT_SECURE_NO_WARNINGS ^
 /external:I "%VC%\include" /external:I "%KIT%\Include\%VER%\ucrt" /external:I "%KIT%\Include\%VER%\shared" ^
 /external:I "%KIT%\Include\%VER%\um" ^
 /Fo"%OBJ%\\" /Fd"%OBJ%\epivoiceprobe_cl.pdb" "%SRC%epivoiceprobe_cli.cpp" || exit /b 1

echo [2/2] link epivoiceprobe.exe
"%BIN%\link.exe" /NOLOGO /WX /MACHINE:ARM64 /SUBSYSTEM:CONSOLE /INCREMENTAL:NO /OPT:REF /OPT:ICF /DEBUG ^
 /PDB:"%OUT%\epivoiceprobe.pdb" /OUT:"%OUT%\epivoiceprobe.exe" ^
 /LIBPATH:"%VC%\lib\arm64" /LIBPATH:"%KIT%\Lib\%VER%\ucrt\arm64" /LIBPATH:"%KIT%\Lib\%VER%\um\arm64" ^
 "%OBJ%\epivoiceprobe_cli.obj" kernel32.lib || exit /b 1

echo BUILD_OK
