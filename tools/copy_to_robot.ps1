<#
.SYNOPSIS
Copies files from this repository into the robot's clone of it, for quick
tests before anything is committed.

.DESCRIPTION
The robot boots from its clone of this repository, in the folder the Pi and
the MentorPi container share:
    on the Pi:            /home/pi/docker/tmp/Ackermann_pi
    inside the container: /home/ubuntu/shared/Ackermann_pi
Each file keeps its place in the repository, so launch\my_bringup.launch.py
goes to Ackermann_pi/launch/my_bringup.launch.py. Windows line endings are
changed to Linux ones on the way.

Copied files are test copies: git on the robot sees them as changed. Before
the next "git pull" on the robot, commit the version you keep on the laptop,
then put the robot's files back with "git restore ." (or delete copied files
that are not in the repository yet), or the pull will refuse.

Safety: the script will not overwrite a robot file that was changed on the
robot itself. It overwrites a robot file only if that file is still the
committed version, or exactly what this script copied there last time.
Anything else stops with a warning and nothing is copied; compare the two,
then add -Force to overwrite.

The robot's address is not stored in this repository. Give it with
-RobotHost, or set the MENTORPI_HOST environment variable once per terminal.
Without either, raspberrypi.local is tried.

.EXAMPLE
.\tools\copy_to_robot.ps1 -RobotHost raspberrypi.local launch\my_bringup.launch.py
#>
param(
    [Parameter(Mandatory = $true, Position = 0, ValueFromRemainingArguments = $true)]
    [string[]] $Files,

    [string] $RobotHost = $(if ($env:MENTORPI_HOST) { $env:MENTORPI_HOST } else { 'raspberrypi.local' }),

    [switch] $Force
)

$ErrorActionPreference = 'Stop'
$target = "pi@$RobotHost"
$repo = (Resolve-Path (Split-Path -Parent $PSScriptRoot)).Path
$clone = '/home/pi/docker/tmp/Ackermann_pi'
$marks = '/home/pi/docker/tmp/.copy_to_robot'   # hashes of what was copied last, outside the clone
$staging = Join-Path ([System.IO.Path]::GetTempPath()) 'copy_to_robot'
New-Item -ItemType Directory -Force $staging | Out-Null

# Text piped to ssh is sent as UTF-8 without a byte order mark (Windows
# PowerShell would otherwise put one in front, and bash cannot read it).
$OutputEncoding = New-Object System.Text.UTF8Encoding $false

function Invoke-Robot([string] $script) {
    # Send a bash script over SSH. Carriage returns are removed on the robot,
    # because Windows adds them when piping text to a program; a byte order
    # mark, if one still arrives, is removed too.
    $out = $script | & ssh -o ConnectTimeout=8 $target "sed '1s/^\xEF\xBB\xBF//' | tr -d '\r' | bash -s"
    if ($LASTEXITCODE -ne 0) { throw "SSH to $RobotHost failed (is the robot on, and is that its address?)" }
    return $out
}

$copied = 0
foreach ($file in $Files) {
    $path = (Resolve-Path -LiteralPath $file -ErrorAction SilentlyContinue)
    if (-not $path) { $path = Resolve-Path -LiteralPath (Join-Path $repo $file) -ErrorAction SilentlyContinue }
    if (-not $path -or -not (Test-Path -LiteralPath $path -PathType Leaf)) { throw "Not found: $file" }
    $path = $path.Path
    if (-not $path.StartsWith($repo + [System.IO.Path]::DirectorySeparatorChar)) {
        throw "$file is not inside the repository $repo"
    }
    $rel = $path.Substring($repo.Length + 1).Replace('\', '/')

    # Linux line endings, and the hash of exactly what will arrive on the robot.
    $bytes = [System.IO.File]::ReadAllBytes($path)
    $text = [System.Text.Encoding]::UTF8.GetString($bytes)
    $lf = [System.Text.Encoding]::UTF8.GetBytes($text.Replace("`r`n", "`n"))
    if ($bytes.Length -ge 3 -and $bytes[0] -eq 0xEF -and $bytes[1] -eq 0xBB -and $bytes[2] -eq 0xBF) {
        $lf = $lf[3..($lf.Length - 1)]     # drop a UTF-8 byte order mark; Linux tools do not expect one
    }
    $local = Join-Path $staging ([System.IO.Path]::GetFileName($path))
    [System.IO.File]::WriteAllBytes($local, [byte[]] $lf)
    $hash = (Get-FileHash -LiteralPath $local -Algorithm SHA256).Hash.ToLower()

    $state = (Invoke-Robot @"
cd '$clone' || { echo NO_CLONE; exit 0; }
f='$rel'
[ -f "`$f" ] || { echo NEW; exit 0; }
cur=`$(sha256sum < "`$f" | cut -d' ' -f1)
[ "`$cur" = '$hash' ] && { echo SAME; exit 0; }
committed=`$(git show "HEAD:`$f" 2>/dev/null | sha256sum | cut -d' ' -f1)
last=`$(cat '$marks'/"`$f".sha256 2>/dev/null)
[ "`$cur" = "`$committed" ] && { echo UNCHANGED_COMMITTED; exit 0; }
[ "`$cur" = "`$last" ] && { echo UNCHANGED_LAST_COPY; exit 0; }
echo CHANGED_ON_ROBOT
"@) | Select-Object -Last 1

    # (if/elseif, not switch: inside a PowerShell switch, "continue" would not
    # move on to the next file)
    if ($state -eq 'NO_CLONE') {
        throw "The robot has no clone at $clone"
    } elseif ($state -eq 'SAME') {
        Write-Host "$rel is already the same on the robot; nothing to copy."
        continue
    } elseif ($state -eq 'CHANGED_ON_ROBOT' -and -not $Force) {
        Write-Warning "$rel was changed on the robot since it was last committed or copied. Nothing was copied. Compare the two, then rerun with -Force to overwrite the robot's copy."
        continue
    } elseif ($state -notin 'NEW', 'UNCHANGED_COMMITTED', 'UNCHANGED_LAST_COPY', 'CHANGED_ON_ROBOT') {
        throw "Unexpected answer from the robot for ${rel}: $state"
    }

    Invoke-Robot "mkdir -p '$clone/$(Split-Path -Parent $rel | ForEach-Object { $_.Replace('\', '/') })'" | Out-Null
    & scp -q -o ConnectTimeout=8 $local "${target}:$clone/$rel"
    if ($LASTEXITCODE -ne 0) { throw "scp failed for $rel" }
    Invoke-Robot "mkdir -p `"`$(dirname '$marks/$rel')`" && echo $hash > '$marks/$rel.sha256'" | Out-Null
    Write-Host "  copied: $rel  ($state)"
    $copied++
}

if ($copied -gt 0) {
    Write-Host ""
    Write-Host "These are test copies. Before the next 'git pull' on the robot: commit the version"
    Write-Host "you keep on the laptop, then in $clone run 'git restore .' (and delete copied"
    Write-Host "files that are not in the repository yet)."
}
