// Page callbacks supply frame timestamps. Only interactive fast-forward
// consults the host work clock. The power driver owns time with the CPU off.
(function () {
  const ARM_HZ = 13000000;
  const BOOT_STEPS = 46000000;
  const WORK_MS = 12;

  function bind(core, { limitFast = false, workClock = () => performance.now() } = {}) {
    let last = null, scripted = false;

    function reset(useTimestamps = scripted) {
      last = null;
      scripted = useTimestamps;
    }

    // Replay target zero means free running. Stop at a positive cycle
    // target until the caller has sampled the machine and advanced it.
    function frame(now, speed, replayTarget = null) {
      const booting = !!core.step && core.step() < BOOT_STEPS;
      const dt = last === null ? 0 : Math.min(0.05, (now - last) / 1000);
      last = now;
      if (replayTarget !== null) {
        const limit = 10000000;
        const batch = replayTarget > 0 ? Math.min(limit, replayTarget - core.cycles()) : limit;
        if (batch > 0) core.runCyc(batch);
      } else if (!scripted && booting && core.run) {
        const start = workClock();
        do {
          core.run(250000);
        } while (core.step() < BOOT_STEPS && !core.poweredOff?.() && workClock() - start < WORK_MS);
      } else if (dt > 0) {
        let cycles = Math.round(ARM_HZ * speed * dt);
        if (!scripted && limitFast && speed > 1) {
          // Keep the desktop speed slider responsive without carrying
          // unfinished work into the next redraw.
          const start = workClock();
          do {
            const chunk = Math.min(200000, cycles);
            core.runCyc(chunk);
            cycles -= chunk;
          } while (cycles > 0 && !core.poweredOff?.() && workClock() - start < WORK_MS);
        } else if (cycles > 0) {
          core.runCyc(cycles);
        }
      }
      return booting;
    }

    return { reset, frame };
  }

  window.DCT3Pacing = { bind, ARM_HZ, BOOT_STEPS };
})();
