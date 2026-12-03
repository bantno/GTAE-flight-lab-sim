@echo off
REM ===================================================================
REM  Yellow Jacket Flight Lab (YJFL) - one-time environment setup.
REM
REM  Run this ONCE per Windows account. It creates a private Python
REM  environment under your own user profile and installs the packages.
REM
REM  NO ADMINISTRATOR RIGHTS ARE NEEDED. Nothing is installed system
REM  wide, no drivers, no services.
REM ===================================================================
setlocal
cd /d "%~dp0"

set "VENV=%USERPROFILE%\.venvs\yjfl"

echo.
echo  Yellow Jacket Flight Lab (YJFL) - setup
echo  ===============================
echo  Target environment: %VENV%
echo.

if exist "%VENV%\python.exe" (
  echo  An environment already exists there.
  echo  Delete it first if you want to start clean:
  echo     rmdir /s /q "%VENV%"
  echo.
  echo  Re-installing packages into the existing environment...
  set "PY=%VENV%\python.exe"
  goto :install
)

REM --- find something that can create the environment -----------------
REM  Every candidate goes through :try_base, which REJECTS the Microsoft Store
REM  stub. A stock Windows has no Python but DOES have
REM     %LOCALAPPDATA%\Microsoft\WindowsApps\python.exe
REM  which is not an interpreter - it is AppInstallerPythonRedirector.exe, a
REM  shim that opens the Store and exits. It is on PATH, so `where python`
REM  finds it, and taking it on trust meant this script skipped the "install
REM  Python" message below and then failed with a bare "creation failed".
call :find_python
if defined BASE goto :have_python

REM --- nothing usable: offer to install Miniconda ---------------------
echo  No usable Python found to build the environment from.
echo.
if exist "%LOCALAPPDATA%\Microsoft\WindowsApps\python.exe" (
  echo  NOTE: there IS a "python.exe" on your PATH, but it is the Microsoft
  echo        Store placeholder, not a real interpreter - running it just
  echo        opens the Store. That is normal on a fresh Windows.
  echo.
)
echo  This script can install Miniconda for you:
echo.
echo    * into your own user profile, NO administrator rights
echo    * nothing system-wide, no drivers, no services
echo    * about 160 MB to download
echo.
echo  Miniconda is preferred over a plain Python install because it can
echo  build the environment at Python 3.12 whatever version it ships with.
echo  A plain install cannot - venv can only copy the version you have, and
echo  pygame-ce has no wheel for 3.13 or newer.
echo.
choice /c YN /n /m "  Install Miniconda now? [Y/N] "
if errorlevel 2 goto :no_python

call :install_miniconda
call :find_python
if not defined BASE goto :no_python
echo.
echo  Miniconda installed.
echo.

:have_python
echo  Building environment from: %BASE%
echo.

REM  Prefer conda if available: pygame-ce needs CPython 3.12, and the base
REM  interpreter is very often newer - miniconda on the development rig is
REM  3.14, which has no pygame wheel at all. conda can build the environment
REM  at the version we need regardless of what the base happens to be; venv
REM  can only clone the base.
set "CONDA="
REM  These MUST cover the same roots as :find_python below, %USERPROFILE%
REM  included - that is where :install_miniconda's fallback installs to. With
REM  it missing, a fresh machine auto-installed Miniconda, found its python,
REM  found no conda, and built the environment with venv from Miniconda's own
REM  base - which ships 3.14, for which there is no pygame-ce wheel. The whole
REM  auto-install path ended at the package step.
for %%C in ("%USERPROFILE%\miniconda3\Scripts\conda.exe" ^
            "%USERPROFILE%\anaconda3\Scripts\conda.exe" ^
            "%LOCALAPPDATA%\miniconda3\Scripts\conda.exe" ^
            "%LOCALAPPDATA%\anaconda3\Scripts\conda.exe" ^
            "%ProgramData%\miniconda3\Scripts\conda.exe" ^
            "%ProgramData%\anaconda3\Scripts\conda.exe") do (
  if not defined CONDA if exist %%C set "CONDA=%%~C"
)

if defined CONDA (
  REM  conda-forge, explicitly, with Anaconda's own channels overridden off.
  REM
  REM  Two reasons, both of which bite on a fresh machine:
  REM   * conda now REFUSES to use repo.anaconda.com until its Terms of
  REM     Service have been accepted, and fails with CondaToSNonInteractive-
  REM     Error. A setup script cannot accept a license agreement on the
  REM     student's behalf, and should not try.
  REM   * Anaconda's default channels carry commercial-use terms that a
  REM     university generally does not want to rely on. conda-forge is
  REM     community-run and has neither problem.
  echo  Creating Python 3.12 environment with conda ^(conda-forge^)...
  "%CONDA%" create -p "%VENV%" python=3.12 -y --override-channels -c conda-forge
  if errorlevel 1 (
    echo.
    echo  conda could not build the environment.
    echo.
    echo  If it complained about Terms of Service, you can either accept
    echo  Anaconda's and re-run this script:
    echo.
    echo      conda tos accept --override-channels --channel https://repo.anaconda.com/pkgs/main
    echo.
    echo  or skip conda entirely - install plain Python 3.12 and re-run:
    echo.
    echo      winget install --scope user Python.Python.3.12
    echo.
  )
) else (
  REM  venv clones the base version, so check it before building something
  REM  that cannot install the packages. Failing here with an explanation
  REM  beats failing at the pip step with a wheel-resolution error.
  "%BASE%" -c "import sys; raise SystemExit(0 if sys.version_info[:2]==(3,12) else 1)" >nul 2>&1
  if errorlevel 1 (
    echo.
    echo  WARNING: the Python found is not 3.12:
    "%BASE%" --version
    echo.
    echo  pygame-ce may have no wheel for it, and the joystick will then not
    echo  work. If the package step below fails, install 3.12 alongside:
    echo.
    echo      winget install --scope user Python.Python.3.12
    echo.
    echo  then delete "%VENV%" and run setup.bat again.
    echo.
  )
  echo  Creating virtual environment...
  "%BASE%" -m venv "%VENV%"
)

set "PY=%VENV%\python.exe"
if not exist "%PY%" set "PY=%VENV%\Scripts\python.exe"
if not exist "%PY%" (
  echo  Environment creation failed.
  pause
  exit /b 1
)

:install
echo.
echo  Installing packages ^(prebuilt wheels only, no compiler needed^)...
echo.
"%PY%" -m pip install --upgrade pip
"%PY%" -m pip install --only-binary=:all: -r requirements.txt
if errorlevel 1 (
  echo.
  echo  Package installation failed. Common cause: the interpreter is a
  echo  Python version with no pygame-ce wheel yet. 3.12 is known good.
  echo.
  pause
  exit /b 1
)

echo.
echo  ===============================================================
echo   Setup complete. Now run:  run.bat
echo  ===============================================================
echo.
"%PY%" tools\preflight.py
echo.
pause
endlocal
exit /b 0


REM ===================================================================
REM  :try_base "<path to python.exe>"
REM
REM  Accept the first candidate that is a REAL interpreter. Keeps the
REM  first one found, so the order of the callers above is the priority
REM  order. Rejects:
REM    * the Microsoft Store stub under WindowsApps (opens the Store,
REM      is not an interpreter, and would otherwise be taken on trust);
REM    * anything that cannot actually run - a dangling PATH entry, a
REM      half-removed install, a launcher with no runtime behind it.
REM  Running `-c "import sys"` is the only honest test: a file existing
REM  and being named python.exe proves nothing on Windows.
REM ===================================================================
REM ===================================================================
REM  :find_python   - set BASE to the first real interpreter we can find
REM
REM  Called twice: once up front, and again after installing Miniconda.
REM  Conda locations come first because conda can build the environment at
REM  3.12 regardless of its own version, which a bare venv cannot.
REM ===================================================================
:find_python
set "BASE="
if exist "%USERPROFILE%\miniconda3\python.exe"    call :try_base "%USERPROFILE%\miniconda3\python.exe"
if exist "%LOCALAPPDATA%\miniconda3\python.exe"   call :try_base "%LOCALAPPDATA%\miniconda3\python.exe"
if exist "%USERPROFILE%\anaconda3\python.exe"     call :try_base "%USERPROFILE%\anaconda3\python.exe"
if exist "%LOCALAPPDATA%\anaconda3\python.exe"    call :try_base "%LOCALAPPDATA%\anaconda3\python.exe"
if exist "%ProgramData%\miniconda3\python.exe"    call :try_base "%ProgramData%\miniconda3\python.exe"
if exist "%ProgramData%\anaconda3\python.exe"     call :try_base "%ProgramData%\anaconda3\python.exe"
for /f "delims=" %%P in ('where python 2^>nul') do call :try_base "%%P"
for /f "delims=" %%P in ('where py 2^>nul') do call :try_base "%%P"
goto :eof


REM ===================================================================
REM  :install_miniconda  - user-scope, unattended, no admin
REM
REM  winget first, because it handles the download and the upgrade path.
REM  If winget is missing (older Windows 10) or has no user-scope installer
REM  for the package, fall back to Anaconda's own installer over HTTPS -
REM  curl has shipped in Windows since 1803, so there is nothing to install
REM  in order to install.
REM
REM  /D= is NSIS's target directory. It must be the LAST argument and must
REM  NOT be quoted, even if the path has spaces - quoting it silently makes
REM  the installer ignore it and use its own default.
REM ===================================================================
:install_miniconda
echo.
echo  Installing Miniconda into your user profile...
echo.
where winget >nul 2>&1
if not errorlevel 1 winget install --exact --id Anaconda.Miniconda3 --scope user --accept-package-agreements --accept-source-agreements --disable-interactivity
call :find_python
if defined BASE goto :eof

echo.
echo  Falling back to the official installer.
echo  Downloading (about 160 MB, this takes a minute)...
set "MCEXE=%TEMP%\Miniconda3-latest-Windows-x86_64.exe"
curl -L --fail -o "%MCEXE%" https://repo.anaconda.com/miniconda/Miniconda3-latest-Windows-x86_64.exe
if errorlevel 1 (
  echo  Download failed - check the network connection.
  goto :eof
)
echo  Installing quietly...
start /wait "" "%MCEXE%" /InstallationType=JustMe /RegisterPython=0 /AddToPath=0 /S /D=%USERPROFILE%\miniconda3
del "%MCEXE%" >nul 2>&1
goto :eof


REM ===================================================================
REM  :no_python  - nothing usable and the user declined the install
REM ===================================================================
:no_python
echo.
echo  Set one up yourself, WITHOUT administrator rights, either:
echo.
echo      winget install --scope user Anaconda.Miniconda3
echo   or winget install --scope user Python.Python.3.12
echo.
echo  With a plain Python install the version matters - use 3.12. Newer
echo  versions have no pygame-ce wheel and the joystick will not work.
echo.
echo  Then close this window, open a NEW one, and run setup.bat again.
echo.
pause
exit /b 1


:try_base
if defined BASE goto :eof
set "CAND=%~1"
if not exist "%CAND%" goto :eof
REM  Reject the Store stub with batch's own substring replacement rather than
REM  `find`: on a machine with Git Bash or GnuWin32 ahead on PATH, `find`
REM  is the Unix one, which takes different arguments, errors out, and leaves
REM  the test silently passing. This needs no external program at all.
set "NOAPP=%CAND:\WindowsApps\=%"
if not "%NOAPP%"=="%CAND%" goto :eof
"%CAND%" -c "import sys; raise SystemExit(0 if sys.version_info >= (3,10) else 1)" >nul 2>&1
if errorlevel 1 goto :eof
set "BASE=%CAND%"
goto :eof
