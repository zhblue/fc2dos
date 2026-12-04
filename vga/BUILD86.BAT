@echo off
set PATH=T:\BIN;%PATH%
rem Turbo C 3.0 defaults to 8086 code generation.  Do not use -1/-2:
rem those enable 186/286 instructions.  Keep sources, objects and release apart.
copy P:\src\*.C . > nul
copy P:\src\BC.H . > nul
tcc -ml -O -It:\INCLUDE -Lt:\LIB BCITY.C INPUT.C TIMER.C SOUND.C MUSIC.C DATA.C VIDEO.C > BUILD86.LOG
if errorlevel 1 goto failed
copy BCITY.EXE Q:\BCITY.EXE >> BUILD86.LOG
if errorlevel 1 goto failed
copy P:\assets\DATA.BIN Q:\DATA.BIN >> BUILD86.LOG
if errorlevel 1 goto failed
copy P:\assets\MUSIC.BIN Q:\MUSIC.BIN >> BUILD86.LOG
if errorlevel 1 goto failed
copy P:\assets\RUN.BAT Q:\RUN.BAT >> BUILD86.LOG
if errorlevel 1 goto failed
if not exist Q:\BCITY.EXE goto failed
if not exist Q:\DATA.BIN goto failed
if not exist Q:\MUSIC.BIN goto failed
if not exist Q:\RUN.BAT goto failed
echo BUILD86 OK >> BUILD86.LOG
exit /b 0
:failed
echo BUILD86 FAILED >> BUILD86.LOG
exit /b 1
