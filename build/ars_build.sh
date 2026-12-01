#!/usr/bin/env bash
# ars_build.sh — one-call build + counter + dll-hash report for NewRacingSystem (ARS).
# Usage:
#   bash build/ars_build.sh            full: vswhere locate, MSBuild Release, report all (default)
#   bash build/ars_build.sh --check    skip the build: source freshness + dll hash triple + FileVersion
# Exits: 2 MSBuild-not-found | <msbuild exit> on compile failure | 3 hash mismatch | 4 deploy missing.

set -u

REPO_POSIX="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO="$(cd "$REPO_POSIX" && pwd -W 2>/dev/null || printf '%s' "$REPO_POSIX")"
BIN="$REPO/bin/Release/ARS.dll"
DIST="$REPO/Dist/AutosportRacingSystem/ARS.dll"

short16() { sha256sum "$1" 2>/dev/null | cut -c1-16; }
dllver()  { powershell -NoProfile -Command "(Get-Item '$1').VersionInfo.FileVersion" 2>/dev/null; }

echo "=== ARS build report ==="

# Deploy root: read the csproj's own GtaScriptsRoot so the script follows the property.
dep_root=$(grep -- "GtaScriptsRoot" "$REPO/NewRacingSystem.csproj" 2>/dev/null \
  | sed -nE 's/.*<GtaScriptsRoot[^>]*>([^<]+)<.*/\1/p' | head -1)
if [ -n "$dep_root" ]; then
  dep_root="${dep_root//\\//}"   # csproj writes backslashes; MSYS tools want forward slashes
  DEPLOY="$dep_root/AutosportRacingSystem/ARS.dll"   # csproj copies into GtaArsScriptsDir = <root>/AutosportRacingSystem
  echo "deploy root: $DEPLOY"
else
  DEPLOY="D:/SteamLibrary/steamapps/common/Grand Theft Auto V/Scripts/AutosportRacingSystem/ARS.dll"
  echo "deploy root: FALLBACK default (csproj GtaScriptsRoot not parsed — check the csproj)"
fi

# Freshness (informational): source newer than the binary?
if [ -f "$BIN" ]; then
  st=$(find "$REPO/src" -name "*.cs" -newer "$BIN" 2>/dev/null | wc -l)
  if [ "$st" -gt 0 ]; then
    echo "freshness: $st .cs file(s) NEWER than bin — binary is stale, e.g.:"
    find "$REPO/src" -name "*.cs" -newer "$BIN" 2>/dev/null | head -3 | sed 's/^/    /'
  else
    echo "freshness: 0 — bin already holds every .cs edit"
  fi
else
  echo "freshness: no dll yet at $BIN"
fi

if [ "${1:-}" != "--check" ]; then
  MSBUILD=$("/c/Program Files (x86)/Microsoft Visual Studio/Installer/vswhere.exe" -latest \
            -requires Microsoft.Component.MSBuild -find "MSBuild/**/Bin/MSBuild.exe" | head -1)
  if [ -z "$MSBUILD" ]; then echo "FAIL: MSBuild not found via vswhere"; exit 2; fi

  out=$("$MSBUILD" "$REPO/NewRacingSystem.sln" -p:Configuration=Release -v:minimal -nologo 2>&1)
  ec=$?
  echo "msbuild exit: $ec"
  echo "$out" | grep -E -- "-> |commit:|error [A-Z]+[0-9]+|FAILED" | head -30
  if [ $ec -ne 0 ]; then
    ver=$(dllver "$BIN")
    echo "bin dll is the LAST SUCCESSFUL build: ${ver:-none}"
    echo "note: a failed compile still consumed its build number"
    exit "$ec"
  fi
  echo "$out" | grep -q -- "commit:" \
    || echo "counter line: none printed (nothing recompiled — source matches bin)"
fi

ver=$(dllver "$BIN")
echo "dll FileVersion: ${ver:-none}"

h_bin=$(short16 "$BIN"); h_dist=$(short16 "$DIST"); h_dep=$(short16 "$DEPLOY")
echo "hash triple: bin=$h_bin | dist=$h_dist | deployed=$h_dep"
if [ -z "$h_dep" ]; then
  echo "deploy proof: MISSING — no ARS.dll in game folder (CopyArsDll skipped? GtaScriptsRoot exists?)"
  exit 4
fi
if [ -z "$h_bin" ] || [ "$h_bin" != "$h_dist" ] || [ "$h_dist" != "$h_dep" ]; then
  echo "deploy proof: MISMATCH — the deployed copy is not this build"
  exit 3
fi
echo "deploy proof: ALL THREE IDENTICAL ($h_bin)"
