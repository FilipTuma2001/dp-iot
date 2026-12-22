# build_on_rpi.ps1 -- the frozen build of the node from the PC in ONE command
# (repo root, PowerShell):
#   powershell -ExecutionPolicy Bypass -File tools\build_fw\build_on_rpi.ps1              # FW 12.x (fw/fw12)
#   powershell -ExecutionPolicy Bypass -File tools\build_fw\build_on_rpi.ps1 -Src fw11    # FW 11.05e
# 1. sends tools/build_fw/* and ONLY the whitelisted sources of the tree
#    (stage.py list --tree -- never secrets.py / config.py / boot.py) to the
#    RPi5; for fw12 also fw/fw12/config.py into cfg/ (the import test under
#    the unix port reads it; it is never staged or frozen),
# 2. runs build_rpi.sh there (Docker),
# 3. fetches out/ (firmware_<FW>_<date>.uf2 + build_<FW>.txt) into
#    fw/fw12/uf2_<FW_VER>/ (12.1 -> uf2_12_1; fw/fw11/uf2_1105e/). The
#    version of fw12 is FW_VER of fw/fw12/report.py. The UF2 stays out of
#    git.
param([string]$Rpi = "user@rpi5.local",
      [ValidateSet("fw12", "fw11")][string]$Src = "fw12",
      [string]$Out = "")
$ErrorActionPreference = "Stop"
$root = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$bf = Join-Path $root "tools\build_fw"
$srcDir = Join-Path $root "fw\$Src"
if ($Src -eq "fw11") { $fw = "11.05e"; $def = "fw\fw11\uf2_1105e" }
else {
    $m = Select-String -Path (Join-Path $root "fw\fw12\report.py") `
        -Pattern '^FW_VER = "([0-9a-z.]+)"'
    if (-not $m) { throw "FW_VER not found in fw/fw12/report.py" }
    $fw = $m.Matches[0].Groups[1].Value
    $def = "fw\fw12\uf2_" + ($fw -replace '\.', '_')
}
if (-not $Out) { $Out = $def }

$names = @(python (Join-Path $bf "stage.py") list --tree $Src)
if ($LASTEXITCODE -ne 0 -or $names.Count -lt 10) { throw "stage.py list failed" }
foreach ($n in $names) {
    if ($n -in @("secrets.py", "config.py", "boot.py")) { throw "$n in the whitelist?!" }
}

ssh $Rpi 'rm -rf ~/build_fw/src ~/build_fw/cfg ~/build_fw/out && mkdir -p ~/build_fw/src ~/build_fw/cfg'
if ($LASTEXITCODE -ne 0) { throw "ssh $Rpi failed" }
$tools = @("Dockerfile", "build.sh", "stage.py", "manifest.py", "build_rpi.sh",
           "mp_check.py", "mp_vectors.json") |
    ForEach-Object { Join-Path $bf $_ }
scp $tools "${Rpi}:build_fw/"
if ($LASTEXITCODE -ne 0) { throw "scp of tools/build_fw failed" }
$files = $names | ForEach-Object { Join-Path $srcDir $_ }
scp $files "${Rpi}:build_fw/src/"
if ($LASTEXITCODE -ne 0) { throw "scp of the sources failed" }
if ($Src -eq "fw12") {
    scp (Join-Path $srcDir "config.py") "${Rpi}:build_fw/cfg/config.py"
    if ($LASTEXITCODE -ne 0) { throw "scp of config.py (import test) failed" }
}

# CRLF from a Windows checkout would break bash in the container
ssh $Rpi ('cd ~/build_fw && sed -i ''s/\r$//'' build.sh build_rpi.sh stage.py manifest.py mp_check.py Dockerfile && FW=' + $fw + ' bash build_rpi.sh')
if ($LASTEXITCODE -ne 0) { throw "BUILD FAILED on the RPi (see the output above)" }

$dst = Join-Path $root $Out
New-Item -ItemType Directory -Force $dst | Out-Null
scp "${Rpi}:build_fw/out/*" $dst
if ($LASTEXITCODE -ne 0) { throw "scp of the result failed" }
Get-ChildItem $dst | Format-Table Name, Length
Get-Content (Join-Path $dst "build_$fw.txt")
