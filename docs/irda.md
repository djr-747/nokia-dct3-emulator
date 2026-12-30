# Exchange a contact over infrared

The handset exchanges a business card with a local peer. Its own
firmware discovers the other device, negotiates a speed and decides
whether to accept the card. You can inspect the received name and
number before saving them to the phone book.

On handsets fitted with infrared, the accessory interface can switch
the serial data path from the cable to an optical transceiver. Data
then travels through that transceiver in both directions. In the
emulator the peer runs in the browser tab or a second terminal.
It exchanges serial bytes without accessing the phone book or SIM.

## Try it in the browser

This example uses an 8210 NSM-3 v5.31 A with a SIM. For other
handsets use the [menu shortcuts](#tested-configurations) below.
Wait for standby. Both browser layouts have an **Infrared** panel
beside the SIM controls. The panel is hidden on handsets without
a supported transceiver.

1. On the phone, press **Menu**, then **9**. Wait for **IR reception
   activated**. The handset returns to standby with the infrared indicator.
2. Open **Infrared** in the browser. Choose **Send to phone…** and
   select a single `.vcf` file.
3. When the phone shows **Business card received**, use **Options**,
   choose **Save** and confirm the name and number. The phone decides
   which fields it can store.
4. To transfer a contact back, click **Receive from phone** first.
   On the handset open the saved contact, choose **Options** and
   select **Send via IR**. Wait for **Business card sent via IR**.
5. Choose **Download contact.vcf** in the browser. Download it before
   receiving another card, switching the phone off or loading another
   image. Each of those actions releases the previous download.

**Cancel** stops the local peer. The phone manages its own timeout.
If the infrared indicator has gone out, activate reception again.
On the 6210, 6250 and 7110 select the phone's own memory in the
Names menu to find the contact you just saved. On the 8890 v12.15 A,
choose **Send via IR** one row above **Print via IR**.

## Use a terminal with the native emulator

This example uses a local pseudo-terminal on Linux. Start the handset
with the infrared port enabled.

```sh
./run 8210 gui IRDAPTY=1
```

In the startup output, find a line like `[irda] peer=/dev/pts/7 SIR 8N1`.
In a second terminal, substitute the printed path and use an existing
vCard as input. Choose a new name for the returned file.

```sh
node tools/irda.mjs /dev/pts/7 --send contact.vcf --receive returned.vcf
```

Use the same handset keys as above. Omit `--receive` to send only or
omit `--send` to listen only. The peer refuses to overwrite an existing
file. `--timeout` sets the time limit for the whole exchange in seconds
(default 120). `--rate` sets the highest offered rate in bit/s (default
115200). For example, use `--rate 19200` to exercise a slower link.

The headless runner also accepts `IRDAPTY=1` with a key replay.
To use an existing TTY in either native runner, replace `IRDAPTY`
with `IRDAPORT` and supply your device path. For example, on Linux
you can start the GUI with the following command.

```sh
./run 8210 gui IRDAPORT=/dev/ttyUSB0
```

The port opens in raw 8N1 mode at 9,600 bit/s and follows the
negotiated rate up to 115,200 bit/s. Both options carry serial
infrared (SIR) frames, including the preamble, frame delimiters,
escaping and frame check sequence. The peer must handle IrDA
framing and negotiation. For an optical link, the hardware must
also convert between serial bytes and infrared pulses.

## Card format

The peer accepts one vCard of up to 4 KiB, including the CRLF line
endings used for transmission. Save this example as `contact.vcf`.

```text
BEGIN:VCARD
VERSION:2.1
N:Ava
TEL:5550100
END:VCARD
```

## How the link works

On the 8210 NSM-3 RM7L board, the DSP switches the MAD accessory
interface to serial infrared (SIR). Driving IRONX low enables the
N400 transceiver. The emulated interface clocks each character
over ten bit periods.
The peer handles decoded bytes. The emulator does not model beam angle,
light intensity or optical pulse shape.

Discovery begins at 9600 bit/s. The peer negotiates the link using
IrLAP and asks the handset's Information Access Service (IAS) for the
OBEX service selector. It sends the contact over TinyTP, dividing it
into PUT requests that fit the packet length advertised by the phone.
In the opposite direction, the phone sends a connectionless OBEX
message. The peer reassembles the fragments before offering the file.

## Tested configurations

Press **Menu** and enter the digits shown. Each of these firmware
versions received a contact and returned it from the phone book in
the headless, SDL and WebAssembly runners. Tests used HLE v2 and
C54x on the default board. The phone may change the vCard fields
when it saves the entry.

| Handset | Product and firmware | Menu digits |
| --- | --- | --- |
| 5210 | NSM-5 v5.40 A | 8 |
| 6110 | NSE-3 v5.48 A | 9 |
| 6130 | NSK-3 v5.61 A | 9 |
| 6150 | NSM-1 v5.23 A | 9 |
| 6210 | NPE-3 v5.56 A | 9 |
| 6250 | NHM-3 v5.00 A | 1 then 2 |
| 7110 | NSE-5 v5.01 A | 9 |
| 8210 | NSM-3 v5.31 A | 9 |
| 8250 | NSM-3D v6.02 J | 9 |
| 8290 | NSB-7 v5.22 A | 9 |
| 8810 | NSE-6 v6.02 A | 9 |
| 8850 | NSM-2 v5.31 A | 9 |
| 8855 | NSM-4 v5.13 P | 8 |
| 8890 | NSB-6 v12.16 A | 9 |

The 6190 NSB-3 v6.13 A uses Menu 9 to lock the keypad. It has
no infrared menu. On the 3310 NHM-5 v5.79 the browser hides the
panel and the native runner rejects a request for an infrared port.

### ROM5 on C54x

All three runners also exchanged contacts on the 8210, 8290,
8850 and 8890 versions listed above using ROM5. Three earlier
versions passed with the following inputs.

| Handset and firmware | Test conditions |
| --- | --- |
| 8210 NSM-3 v5.21 A | Settings embedded in the original image |
| 8850 NSM-2 v5.26 A | Embedded settings, channel 1 at −84 dBm |
| 8890 NSB-6 v12.15 A | Matching MCU and PPM, channel 1 at −84 dBm |

### Transfer checks

On the 8210 NSM-3 v5.31 A with ROM6, the native runners and both
browser layouts returned the same 57 bytes at 115200 bit/s. The
WebAssembly tests also sent a 301-byte vCard in seven PUT requests
at 19200 bit/s. Both backends recovered from loss of the peer and
accepted another card after reactivation. HLE v2 also accepted
the short card at 9600, 38400 and 57600 bit/s.

With `IRDAPORT` on Linux, two linked virtual TTYs carried a contact
in both directions at 115,200 bit/s. The headless 8210 NSM-3 v5.31 A
returned 57 bytes and the 6110 NSE-3 v5.48 A in the SDL GUI returned
44 bytes. Both tests used C54x.

The supported application is contact exchange. Other handset builds,
physical infrared adapters, modem service and general file transfer
have not been verified. The CLI timeout uses host time. The phone's
reception timer uses handset time.
