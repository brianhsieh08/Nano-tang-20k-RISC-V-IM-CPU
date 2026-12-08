# Starts the whole game: FPGA board + Arduino + Xbox controller.
#
#   1. hands the FPGA board's USB port to WSL
#   2. loads the FPGA design and the renderer (load_game.sh)
#   3. opens the controller window, which talks to the Arduino
#
# The Arduino already has the game on it; this does not upload the sketch.
# Change these two if Windows gives the devices different names
# ("usbipd list" shows the board as "USB Debugger" with its bus id).
$BoardBusId  = '2-5'
$ArduinoPort = 'COM8'

$here = Split-Path -Parent $MyInvocation.MyCommand.Path

# 1. the board shows up in WSL as /dev/ttyUSB1 once it is attached
#    (the first attach after a replug often fails, so try a few times)
$attached = $false
foreach ($try in 1..8) {
    if (wsl -d Ubuntu -u root -- ls /dev/ttyUSB1 2>$null) { $attached = $true; break }
    usbipd attach --wsl --busid $BoardBusId 2>$null | Out-Null
    Start-Sleep -Seconds 3
}
if (-not $attached) {
    Write-Host "The FPGA board did not show up in WSL. Is it plugged in? (usbipd list)"
    exit 1
}

# 2. design + renderer
$hereInWsl = wsl -d Ubuntu -- wslpath -a ($here -replace '\\', '/')
wsl -d Ubuntu -u root -- bash "$hereInWsl/load_game.sh"
if ($LASTEXITCODE -ne 0) { Write-Host "Loading the board failed."; exit 1 }

# 3. controller window (only one program can use the Arduino's port at a time)
$open = Get-Process python -ErrorAction SilentlyContinue |
        Where-Object { $_.MainWindowTitle -like '*controller bridge*' }
if ($open) {
    Write-Host "Controller window is already open."
} else {
    # "py" is the Python launcher; plain "python" on this PC is only the Store shortcut
    Start-Process py -ArgumentList 'controller_bridge.py', '--port', $ArduinoPort `
                  -WorkingDirectory "$here\utility"
}
Write-Host "Ready. Press Start on the controller."
