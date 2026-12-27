// mbus_bridge — present the emulated phone's MBUS service bus on a host serial port,
// so a REAL DCT3 service tool (WinTesla / EepromTools / NokiX, e.g. under Wine) can talk
// to the emulated firmware over the genuine FBUS/MBUS service protocol. The tool emits the
// real frames; the emulated firmware runs the real service handlers (read-memory 0xD4,
// EEPROM write 0x64, FAID, …); we just carry the wire. With EE5110SAVE the result is a
// faithfully-provisioned EEPROM — no firmware patch, no HLE, no offline crypto.
//
// Transport modelled = the MBUS UART (0x18/0x19/0x1A); set the tool to MBUS mode. The
// phone↔tool framing is half-duplex single-wire, so inbound bytes are echoed back to the
// tool (the line echo real MBUS tools expect) unless disabled.
//
// The host and the built-in client use the same MBUS service peer timing.

#ifndef DCT3_MBUS_BRIDGE_H
#define DCT3_MBUS_BRIDGE_H

struct Mad2;

// Open the bridge. If `port` is a non-empty device path, open it (a real/virtual COM,
// raw 9600 8N1). If NULL/empty, allocate a PTY and print its slave path to stderr (symlink
// it into Wine: `ln -s <slave> ~/.wine/dosdevices/com3`). `echo` != 0 mirrors inbound bytes
// back to the tool (single-wire MBUS line echo). Returns the master fd, or -1 on failure.
int  mbus_bridge_open(const char* port, int echo);

// Feed one staged byte per empty RX FIFO after the peer turnaround.
// Call every instruction to catch short receive windows. No system calls.
void mbus_bridge_feed(struct Mad2* m);

// Poll every 4096 reference cycles by default. Batch host I/O, line echo
// and handset output separately from per-instruction delivery.
void mbus_bridge_poll(struct Mad2* m, int fd);

void mbus_bridge_close(int fd);

// Warm reboot: the bridge fd stays open (closing would hang up the tool's end
// of the pair — tty0tty HUP on last close — and kill win98-era tools that can't
// handle a line drop). Drain bytes staged for the dead session instead; the
// rebooted firmware starts with a clean line and the tool never sees a drop.
void mbus_bridge_reboot(void);

#endif // DCT3_MBUS_BRIDGE_H
