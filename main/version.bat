del version.h

echo #ifndef VERSION_H >>version.h
echo #define VERSION_H >>version.h
echo. >>version.h
echo. >>version.h

@REM for /f "delims=" %%i in ('git describe --tags --dirty') do (set a=%%i)
@REM echo #define GIT_VERSION "%a%" >>version.h
@REM echo. >>version.h
@REM echo. >>version.h

for /f "delims=" %%i in ('git rev-parse HEAD') do (set b=%%i)
echo #define GIT_COMMIT "%b%" >>version.h
echo. >>version.h
echo. >>version.h


echo #endif // VERSION_H >>version.h
