# MBus service tools

The native emulator exposes the handset's MBus UART on a host serial port.
A service tool sends MBus frames and the emulated handset firmware handles
them. Use **MBus** mode at **9600 baud, 8N1** in the service tool. Available
operations depend on the firmware and handset.

## Connect a service tool

Build the SDL app with `make gui`. On Linux, a tty0tty null-modem pair gives
both ends modem control lines such as DTR and RTS. With the driver loaded and
the ports accessible to your user, start the emulator as follows.

```sh
MBUSBRIDGE=1 DSP54_COSIM=1 ./run 5110 gui
```

The emulator prints both ends of the pair. For example, when it opens
`/dev/tnt0`, connect the service tool to `/dev/tnt1`. For a Windows tool
running under Wine, map that end to a COM port in its Wine prefix and
select the port in the tool. Power on the handset with **P** if it starts off.
Wait for the firmware to boot before connecting.

Use `MBUSPORT=/dev/tnt0` to select a serial endpoint explicitly.
`MBUSPTY=1` gives a plain pseudoterminal for a byte-oriented client. Pick
tty0tty for a tool that needs modem control lines. The bridge echoes
tool bytes by default to model the single-wire line.

## External launcher shortcut

The launcher accepts `noktool`, `eeprom`, `faid`, `koci`, `nfree` and `rolis`
as shortcuts. They call your own executable launcher, with the model and
tool name as arguments. Supply the launcher and service-tool software
separately.

```sh
MBUS_TOOL_LAUNCHER=/path/to/your/launcher ./run 5110 noktool
```

The default launcher path is `~/fresh-start.sh`. A `FW=` override is
passed to the launcher through its environment.

## Keep service changes

Use a copy of your flash and EEPROM when trying a write operation.
On the 5110, set `EE5110SAVE=/path/to/eeprom.bin` before launch to save the
external EEPROM on exit. Load that file on the next run with `EE5110=`.
On flash-backed models, press **F9** to save flash and NVRAM.

For troubleshooting, set `MBUSLOG=1` to see bytes traveling in both
directions. Keep the capture private. Service frames can contain handset
identity and EEPROM data.
