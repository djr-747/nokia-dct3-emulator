# Upgrading from the July 2026 emulator

Native ROM4 and ROM6 co-simulation now support local calls and SMS, as well
as calls and SMS between emulators through the Internet relay. The
[backend matrix](../README.md#what-each-dsp-backend-supports) lists the
features for each backend.

1. **Build in a fresh checkout.** Install the [current dependencies](../README.md#build-the-sdl-app)
   and run `make gui`. For the browser, run `make WEB_FW= all` and
   `make serve`, then load your flash image in the page.
2. **Bring over your firmware.** Keep your original files and work from
   copies. The [firmware layout](../README.md#firmware-and-dsp-images) shows
   where the launcher looks for handset images and the matching DSP
   `program.be16` and `drom.txt`. To point at an existing handset image,
   use `DSP54_COSIM=1 ./run 3310 gui 'FW=/path/to/3310.fls'`.
3. **Carry over persistent data.** Back up your full flash or matching
   NVRAM, I²C EEPROM and software SIM before switching. Load a full flash
   with `FW=`, separate flash NVRAM with `EEPROM=`, an I²C EEPROM dump
   with `EE5110=`, or a software SIM with `SIM_IN=`. Use a fresh
   `SIM_OUT=card.d3sim` to migrate an old card, keeping the source intact.
   The [SIM guide](../docs/native-sim.md) covers the native and browser pickers.
   Export browser NVRAM
   before changing sites or clearing browser storage. Start with a cold
   boot and recreate any saved machine or DSP snapshots. See
   [Save handset and SIM state](../README.md#save-handset-and-sim-state).
4. **Update old launch scripts.** Check the [current launcher examples](../README.md#firmware-and-dsp-images).
   The old `POBIT` power-on override is gone and the handset profile
   now supplies that setting. Drop the old software SIM environment
   variables. A saved card always carries its location information.
5. **Enroll for Internet calls and SMS.** This requires native co-sim.
   Use `python3 tools/gsm_link.py join` with an invite from your relay
   operator. The [relay setup instructions](../README.md#internet-calls-and-sms)
   explain how to start the emulator and confirm it is connected.

See [Known issues](../README.md#known-issues) for current handset, call
setup and platform limitations.
