# TripleTEC setup and natural-language control

Give this file to an AI assistant that can run commands on the local computer and access its USB devices. Extract the entire ZIP and run commands from the directory containing this file. The package controls channel 1 (CH1) on one STM32F103RCT6 TripleTEC board. The tested setup uses 64-bit Windows and a CMSIS-DAP v2 probe connected to the controller over SWD.

## When the user says “Set it up”

1. In PowerShell, run `py -3.12 --version`. If only `python` is available, check that it reports Python 3.12 and substitute `python` for `py -3.12` in the commands below. If Python is missing, run `winget install --exact --id Python.Python.3.12 --scope user`, then open a new terminal.
2. Install OpenOCD and check the host tools. The installer downloads the pinned xPack release, verifies its SHA-256, and installs it in the package’s `.tools` directory. For an offline install, pass the official ZIP to `py -3.12 host/setup_openocd.py --archive "path\to\archive.zip"`. The package includes a compiled firmware image for normal operation. [Official xPack OpenOCD release](https://github.com/xpack-dev-tools/openocd-xpack/releases/tag/v0.12.0-7)

   ~~~powershell
   py -3.12 host/setup_openocd.py
   py -3.12 host/tec.py doctor
   ~~~

3. Ask the user to connect the STM32 and the SWD probe. For a Pico running the **custom GP6/GP7 probe firmware**, connect physical pin **8 to H1 GND**, **9 (GP6) to H1 SWK**, and **10 (GP7) to H1 SWD**. Leave H1’s 3.3 V pin open and power each board through its own USB port. For other probes, follow the probe’s instructions for GND, SWCLK, SWDIO, and the target reference voltage.
4. Run `py -3.12 host/tec.py status`. This read-only check verifies the board image and reads live telemetry. If the device is disconnected, report “Local tools configured. Waiting for the board.” Report the board ready only after a successful read. Setup ends here and leaves the current output state unchanged.

**After setup, proactively tell the user:** “You can now say **‘Start,’ ‘Stop,’ or ‘Status.’** You can also say **‘Start for four minutes’** and the run will stop automatically. Try **‘Status’** first.”

## When the user requests an action

| User says | Run from the package root | What to report |
| --- | --- | --- |
| Start | `py -3.12 host/tec.py start` | Start the CH1 long-run profile. Confirm startup once the board reports kind 7, run state 4, and fault 0. |
| Start for four minutes | `py -3.12 host/tec.py start --seconds 240` | Report startup and the time limit. For a different duration, convert the user’s request to seconds (1 to 21,600). |
| Status / What’s the temperature? | `py -3.12 host/tec.py status` | From the latest successful read, report run state, copper block temperature, dew point, requested output, onboard current reading, and fault. If the read fails, tell the user the current status is unavailable. |
| Stop / Shut it down | `py -3.12 host/tec.py stop` | Request a stop immediately. Report “Stop confirmed” only when the exit code is 0, `stop_ack` contains an acknowledgement, and `off_verified` is `true`. |

Before the first powered run, confirm that the TEC supply branch and wiring are rated for the load, the 12 V supply can be disconnected, coolant is flowing, and the fans are spinning. While cooling is required, the long-run profile pulses CH1 for 47.5 ms in each 50 ms period (95% duty). Pulses can pause at the target temperature. The firmware’s overcurrent trip corresponds to approximately 43 A using the nominal sensor calibration. The supply branch can exceed that current before a trip.

The host maintains a heartbeat in the background. The default time limit is six hours. **Repeating “Start” during a run keeps the original deadline.** If the user asks for a different duration, explain the active run and let them decide whether to stop it, verify output is off, and start again.

If startup is rejected or a fault occurs, report the last stage and reason. Keep the board’s protection active and wait for the user’s next instruction. If communication drops before the output is confirmed off, report “Stop unconfirmed.” If the TEC could still be energized, ask the user to disconnect its 12 V supply and keep coolant circulating. During an active session, the firmware trips after approximately 1.5 seconds without a heartbeat.

If asked to wait for a timed run to finish, read its `id` from `%LOCALAPPDATA%\TripleTEC\Controller\active.json`. Track `runs\<id>\state.json` under the same directory. Use `reason`, `error`, `stop_ack`, and `off_verified` to report whether the full duration elapsed and whether the controller confirmed output off.

## If the board’s firmware does not match

The bundled long-run image is `firmware/tripletec-bench.bin` (**35,928 bytes**, SHA-256 `f66e7fdadc5d044faf4eb1986b9134c6ba67f9c90ca0d56ae52cd45857717f61`). Its matching `firmware/telemetry-symbol.json` identifies the RAM addresses for this build.

If the status check reports an image mismatch after a board swap, tell the user. Flash only after the user explicitly requests it, the target is confirmed as this TripleTEC board model, and the TEC’s 12 V supply is disconnected. Keep USB power connected and close any host controller holding the probe. Run the following commands from the package root. The backup is written to the current directory.

~~~powershell
$ocd = ".\.tools\openocd\bin\openocd.exe"
$opts = @("-s",".\.tools\openocd\openocd\scripts","-f","interface/cmsis-dap.cfg","-c","cmsis-dap backend usb_bulk","-c","transport select swd","-f","target/stm32f1x.cfg","-c","adapter speed 500","-c","reset_config none")
$backup = "stm32-backup-" + [guid]::NewGuid().ToString("N") + ".bin"
& $ocd @opts -c "init; reset halt; flash probe 0; flash read_bank 0 $backup 0 262144; reset run; shutdown"
if ($LASTEXITCODE -ne 0 -or (Get-Item -LiteralPath $backup -ErrorAction Stop).Length -ne 262144) { throw "Board backup failed" }
if ((Get-FileHash -LiteralPath "firmware/tripletec-bench.bin" -Algorithm SHA256).Hash -ne "f66e7fdadc5d044faf4eb1986b9134c6ba67f9c90ca0d56ae52cd45857717f61") { throw "Firmware image checksum mismatch" }
& $ocd @opts -c "program firmware/tripletec-bench.bin verify reset exit 0x08000000"
if ($LASTEXITCODE -ne 0) { throw "Flash programming or verification failed. Keep the TEC supply disconnected." }
py -3.12 host/tec.py status
~~~

After flashing, keep the TEC’s 12 V disconnected while checking the image identity and confirming output is off. To rebuild from source, add Arm GNU Toolchain 15.2.Rel1 to `PATH`, run `py -3.12 firmware/src/scripts/build.py firmware`, and compare the SHA-256 of `firmware/src/build/stm32/tripletec-bench.bin` with the checksum above.
