# remote_run.ps1 - v36 remote-operation wrapper for jog_record.
#
# Used when Muse drives a session over SSH (Tailscale +
# Windows OpenSSH; see docs/remote-access-setup.md). It
# guarantees the two things an SSH session needs:
#   * the working directory is the package root, so
#     jog_record finds points_library.json, calibration.json
#     and session_log.txt where it expects them, and
#   * Python runs unbuffered (-u and PYTHONUNBUFFERED=1)
#     with --home-speed 100, so every output line reaches
#     the SSH client live, as it is printed.
#
# All extra arguments are passed straight through to
# jog_record.py. Examples (from the package root):
#   .\hand\remote_run.ps1                      interactive session
#   .\hand\remote_run.ps1 --check              setup check, NO robot
#   .\hand\remote_run.ps1 --script cmds.txt    scripted session
#   .\hand\remote_run.ps1 --script cmds.txt --speed 10
#
# If --home-speed is passed again in the extra arguments,
# the later value wins (argparse takes the last one).
# jog_record itself tees all bridge output into
# session_log.txt in the package root (v33), exactly as in
# a local run, so the wrapper does not need its own tee.

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root
$env:PYTHONUNBUFFERED = "1"
& py -3.11 -u hand\jog_record.py --home-speed 100 @args
exit $LASTEXITCODE
