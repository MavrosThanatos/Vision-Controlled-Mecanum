<#
    deploy.ps1 -- push the Pi-side source to the robot.

    Run from anywhere; paths are resolved relative to this script.
    Your laptop must be joined to picocar-net first.

        .\raspberry_pi\deploy.ps1              # copy code + tests
        .\raspberry_pi\deploy.ps1 -NoTests     # code only
        .\raspberry_pi\deploy.ps1 -Console     # copy, then open the manual console

    __pycache__ is never copied: it is this machine's bytecode and the Pi runs a
    different Python version.

    Enforced with Get-ChildItem -File rather than a narrow glob: 'tools\*'
    matches __pycache__, and scp without -r fails outright on a directory, while
    a glob of '*.py' would silently stop shipping ap_capture.sh.
#>
[CmdletBinding()]
param(
    [string]$PiHost  = '192.168.42.1',
    [string]$PiUser  = 'admin',
    [string]$Dest    = '~/picocar',
    [switch]$NoTests,
    [switch]$Console
)

$ErrorActionPreference = 'Stop'

$repo    = Split-Path -Parent $PSScriptRoot
$target  = "$PiUser@$PiHost"

function Invoke-Step($label, [scriptblock]$body) {
    Write-Host "==> $label"
    & $body
    if ($LASTEXITCODE -ne 0) { throw "$label failed (exit $LASTEXITCODE)" }
}

# Reachability first — otherwise every scp below hangs on its own TCP timeout.
Invoke-Step "checking $PiHost is reachable" {
    ssh -o ConnectTimeout=5 -o BatchMode=no $target 'true'
}

Invoke-Step 'creating directories' {
    ssh $target "mkdir -p $Dest/raspberry_pi/tcp_client $Dest/raspberry_pi/camera $Dest/raspberry_pi/cards $Dest/raspberry_pi/tools $Dest/tests"
}

Invoke-Step 'copying tcp_client' {
    scp -q "$repo\raspberry_pi\tcp_client\*.py" "${target}:$Dest/raspberry_pi/tcp_client/"
}

# __init__.py is empty but must travel: tools/camera_check.py imports
# camera.capture, and without it the failure is an ImportError on the Pi that
# reads as "the camera code is broken" rather than "one empty file is missing".
Invoke-Step 'copying camera' {
    scp -q "$repo\raspberry_pi\camera\*.py" "${target}:$Dest/raspberry_pi/camera/"
}

# Same __init__.py argument as camera above.
Invoke-Step 'copying cards' {
    scp -q "$repo\raspberry_pi\cards\*.py" "${target}:$Dest/raspberry_pi/cards/"
}

Invoke-Step 'copying tools' {
    $files = @(Get-ChildItem -File "$repo\raspberry_pi\tools\*" |
               ForEach-Object { $_.FullName })
    scp -q @files "${target}:$Dest/raspberry_pi/tools/"
}

# setup_ap.sh travels with the code so a password change in .env can be
# reapplied from the Pi. It cannot bootstrap the AP: this script only runs once
# the AP is already up, so the first copy has to be done by hand.
Invoke-Step 'copying setup_ap.sh' {
    scp -q "$repo\raspberry_pi\setup_ap.sh" "${target}:$Dest/raspberry_pi/"
}

if (-not $NoTests) {
    # rmp_vectors.json is the contract between the two codec implementations —
    # it travels with the tests or the tests prove nothing.
    Invoke-Step 'copying tests' {
        scp -q "$repo\tests\*.py" "$repo\tests\rmp_vectors.json" "${target}:$Dest/tests/"
    }
}

Write-Host ''
Write-Host "Deployed to ${target}:$Dest"
Write-Host ''

if ($Console) {
    Write-Host '==> opening manual console (Ctrl-C to quit)'
    ssh -t $target "cd $Dest/raspberry_pi; python3 tools/manual_console.py"
} else {
    Write-Host 'Next, on the Pi:'
    Write-Host "    ssh $target"
    Write-Host "    cd $Dest/raspberry_pi && python3 tools/manual_console.py"
    Write-Host "    cd $Dest/raspberry_pi && python3 -m tools.camera_check   # capture gate"
    Write-Host ''
    Write-Host 'Or re-run this script with -Console to do both.'
}
