@echo off
rem Costruisce installer\G-Controller-VERSIONE.msi: gc-app in release, poi l'installatore
rem con WiX 5 (strumento dotnet locale, vedi dotnet-tools.json). La versione e' quella
rem della sezione [package] di crates\gc-app\Cargo.toml (la prima riga "version").
setlocal
cd /d "%~dp0.."
set "VER="
for /f "tokens=2 delims==" %%v in ('findstr /b /c:"version" crates\gc-app\Cargo.toml') do if not defined VER set "VER=%%~v"
if not defined VER (
  echo Versione non trovata in crates\gc-app\Cargo.toml
  exit /b 1
)
set "VER=%VER: =%"
set "VER=%VER:"=%"
rem Le licenze dei crate (Licenze-terze-parti.txt) devono seguire Cargo.lock: si controlla
rem prima di costruire, senza rete (cargo metadata --offline).
python -B installer\terze_parti.py --controlla || exit /b 1
rem SDL3.dll finisce nell'installatore: deve essere quella verificata (riga di vendor\sdl3\SHA256SUMS).
set "SDLOK="
for /f "skip=1 delims=" %%h in ('certutil -hashfile vendor\sdl3\SDL3.dll SHA256 ^| findstr /v /c:"CertUtil"') do if not defined SDLOK (
  findstr /b /c:"%%h  SDL3.dll" vendor\sdl3\SHA256SUMS >nul && set "SDLOK=1"
)
if not defined SDLOK (
  echo SDL3.dll diversa da quella verificata: vedi installer\README.md
  exit /b 1
)
cargo build --release -p gc-app || exit /b 1
dotnet tool restore || exit /b 1
dotnet wix build installer\G-Controller.wxs installer\Interfaccia.wxs -d Version=%VER% -loc installer\it-IT.wxl -culture it-IT -ext WixToolset.UI.wixext -ext WixToolset.Util.wixext -arch x64 -o installer\G-Controller-%VER%.msi || exit /b 1
echo Fatto: installer\G-Controller-%VER%.msi
