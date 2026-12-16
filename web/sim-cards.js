// One card library and image format for the classic UI, mobile UI and nav.mjs.
// No host path or card contents ever enter the asset manifest or a network request.
(function (root) {
  "use strict";
  const profiles = ["Default", "Telstra", "Optus"];
  const legacyKey = "dct3_swsim_v1";
  const lastKey = "dct3.sim.selected";
  const maxImport = 65536;

  function engine(mod) {
    function bytes(n, use) {
      if (!Number.isInteger(n) || n < 1 || n > maxImport) throw Error("Invalid SIM image size");
      const p = mod._malloc(n);
      if (!p) throw Error("No space for SIM image");
      try { return use(p); } finally { mod._free(p); }
    }
    function upload(data, load) {
      return bytes(data.length, p => {
        mod.HEAPU8.set(data, p);
        if (!load(p, data.length)) throw Error("SIM rejected. The previous card is still mounted.");
      });
    }
    function providerBytes(name) {
      const data = new Uint8Array(17).fill(255);
      if (name) {
        if (!/^[A-Za-z0-9 ._-]{1,16}$/.test(name)) throw Error("Use up to 16 letters, digits, spaces, dots, dashes or underscores.");
        data[0] = 0;
        for (let i = 0; i < name.length; i++) data[i + 1] = name.charCodeAt(i);
      }
      return data;
    }
    return {
      create(name) {
        const id = profiles.findIndex(label => label.toLowerCase() === name.toLowerCase());
        if (id < 0 || !mod._dct3_web_sim_new(id)) throw Error("Unknown SIM profile");
      },
      profile: () => profiles[mod._dct3_web_sim_profile()],
      writes: () => mod._dct3_web_sim_writes() >>> 0,
      pending: () => !!mod._dct3_web_sim_pending(),
      present: () => !!mod._dct3_web_get_sim(),
      insert: yes => mod._dct3_web_set_sim(yes ? 1 : 0),
      load: data => upload(data, mod._dct3_web_sim_load),
      save() {
        const n = mod._dct3_web_sim_save(0, 0);
        return bytes(n, p => {
          if (mod._dct3_web_sim_save(p, n) !== n) throw Error("SIM save failed");
          return new Uint8Array(mod.HEAPU8.subarray(p, p + n));
        });
      },
      setProvider(name) {
        upload(providerBytes(name), mod._dct3_web_sim_set_spn);
      },
      networkCopy(network, provider) {
        if (network !== "" && !/^\d{3}-\d{2}$/.test(network)) throw Error("Unknown test network.");
        const spn = providerBytes(provider);
        const copy = mod.cwrap("dct3_web_sim_network", "number", ["string", "array", "number", "number"]);
        const size = mod._dct3_web_sim_save(0, 0);
        return bytes(size, p => {
          if (copy(network, spn, p, size) !== size)
            throw Error("Cannot configure this SIM. Try a standard test profile.");
          return mod.HEAPU8.slice(p, p + size);
        });
      }
    };
  }

  function database() {
    return new Promise((resolve, reject) => {
      const request = indexedDB.open("dct3-sim-cards", 1);
      request.onupgradeneeded = () => request.result.createObjectStore("cards");
      request.onerror = () => reject(request.error);
      request.onblocked = () => reject(Error("Close other tabs to open SIM storage"));
      request.onsuccess = () => {
        const db = request.result;
        db.onversionchange = () => db.close();
        resolve(db);
      };
    });
  }

  function query(db, operation) {
    return new Promise((resolve, reject) => {
      const tx = db.transaction("cards", "readonly");
      const request = operation(tx.objectStore("cards"));
      tx.oncomplete = () => resolve(request.result);
      tx.onabort = () => reject(tx.error);
    });
  }

  // Test for another tab's changes inside the same read/write transaction.
  // Save As uses add(), so even racing copies cannot overwrite a card.
  function commit(db, name, data, previous) {
    return new Promise((resolve, reject) => {
      const tx = db.transaction("cards", "readwrite");
      const cards = tx.objectStore("cards");
      let conflict;
      tx.onabort = () => reject(conflict || (tx.error?.name === "ConstraintError"
        ? Error("That SIM name is taken. Choose another name.") : tx.error));
      tx.oncomplete = () => resolve();
      if (!previous) { cards.add(data, name); return; }
      const check = cards.get(name);
      check.onsuccess = () => {
        const old = check.result;
        if (!(old instanceof Uint8Array) || old.length !== previous.length ||
            !old.every((b, i) => b === previous[i])) {
          conflict = Error("This SIM changed in another tab. Use Save As.");
          tx.abort();
        } else {
          cards.put(data, name);
        }
      };
    });
  }

  function attach(mod, autoSave) {
    const slot = document.getElementById("sim-tray");
    const sim = engine(mod);
    const find = key => slot.querySelector('[data-sim="' + key + '"]');
    slot.innerHTML = [
      '<summary>SIM cards <span data-sim="state"></span></summary>',
      '<div class="sim-fields">',
      '<label>Test profile<select data-sim="profile"></select></label>',
      '<button type="button" data-sim="new">New SIM</button>',
      '<label>Saved in this browser<select data-sim="list"></select></label>',
      '<button type="button" data-sim="load">Load SIM</button>',
      '<label>Copy name<input data-sim="name" maxlength="64" autocomplete="off" placeholder="My SIM"></label>',
      '<button type="button" data-sim="copy">Save As</button>',
      '<button type="button" data-sim="save">Save SIM</button>',
      '<button type="button" data-sim="toggle">Remove SIM</button>',
      '<button type="button" data-sim="import">Import file</button>',
      '<input data-sim="file" type="file" accept=".d3sim,.swiccfs,.swsim,.bin" hidden>',
      '<button type="button" data-sim="export">Export .d3sim</button>',
      '<small>Cards stay on this device. Export a copy before clearing browser data. The phone may ask for a restart after insertion.</small>',
      '<output role="status" data-sim="message"></output></div>'
    ].join("");
    const list = find("list"), message = find("message"), input = find("name");
    const legacy = new Map();
    let db, name = "", original, saved = 0, busy = false, started = false;
    let defaultCard = true, startup, storageError = "", autoPaused = false;
    for (const title of profiles) find("profile").add(new Option(title, title));

    const dirty = () => started && sim.writes() !== saved;
    function report(error) {
      message.textContent = error?.message || String(error);
      message.classList.add("sim-error");
      slot.open = true;
    }
    function notify(text) {
      message.textContent = text;
      message.classList.remove("sim-error");
    }
    function refresh() {
      if (!started) return;
      const pending = sim.pending(), present = sim.present() || pending;
      const title = (name || sim.profile()) + (dirty() ? " *" : "") +
        (pending ? " · inserting" : present ? "" : " · removed");
      if (find("state").textContent !== title) find("state").textContent = title;
      find("toggle").textContent = present ? "Remove SIM" : "Insert SIM";
      const box = document.getElementById("chk-sim");
      if (box) box.checked = present;
      const pin = document.getElementById("chk-pin");
      if (pin) pin.checked = !!(mod._dct3_web_sim_pin_state() & 1);
      for (const button of slot.querySelectorAll("button")) button.disabled = busy;
      find("load").disabled = busy || !list.options.length;
      find("copy").disabled = busy || !db;
      find("save").disabled = busy || !name || !db;
    }
    function selected(value) {
      try {
        if (value) localStorage.setItem(lastKey, value);
        else localStorage.removeItem(lastKey);
      } catch (_) { /* explicit Load remains available */ }
    }
    function bind(title, data) {
      name = title;
      original = data;
      saved = sim.writes();
      autoPaused = false;
      defaultCard = false;
      selected(title);
      input.value = "";
      const pin = document.getElementById("in-pin");
      if (pin) pin.value = "";
    }
    function displayList(names) {
      list.replaceChildren();
      for (const title of names) list.add(new Option(title, title));
      for (const title of legacy.keys()) list.add(new Option(title + " (original)", "/" + title));
      if (name && names.includes(name)) list.value = name;
    }
    async function reloadList() {
      displayList(db ? await query(db, cards => cards.getAllKeys()) : []);
    }
    const ready = (async () => {
      try {
        const encoded = localStorage.getItem(legacyKey);
        if (encoded && encoded.length <= Math.ceil(maxImport / 3) * 4)
          legacy.set("Classic SIM", Uint8Array.from(atob(encoded), ch => ch.charCodeAt(0)));
      } catch (_) { storageError = "Could not read the old SIM. Its original is unchanged."; }
      try {
        db = await database();
        await reloadList();
        let title;
        try { title = localStorage.getItem(lastKey); } catch (_) {}
        if (title) {
          const data = await query(db, cards => cards.get(title));
          if (data) startup = { title, data };
        }
      } catch (_) {
        storageError = "Local SIM storage unavailable. Use file import and export.";
        db = null;
        displayList([]);
      }
    })();

    async function save(copy, automatic = false) {
      if (!db) throw Error("Browser storage is unavailable. Export the SIM to a file.");
      const title = (copy || name).trim().replace(/\.d3sim$/i, "");
      if (!title || title.length > 64 || /[\\/\x00-\x1f]/.test(title) || title.startsWith("."))
        throw Error("Enter a copy name without path separators.");
      const version = sim.writes();
      const data = sim.save();
      try {
        await commit(db, title, data, copy ? null : original);
      } catch (err) {
        // Do not repeatedly reopen a conflict in front of a running phone.
        // A successful manual save, Save As or replacement resumes autosave.
        if (automatic || !copy) autoPaused = true;
        throw err;
      }
      autoPaused = false;
      name = title;
      saved = version; // a write during the transaction stays dirty
      original = data;
      defaultCard = false;
      selected(name);
      if (!automatic) input.value = "";
      if (copy || !automatic) await reloadList();
      notify("Saved " + title + (dirty() ? ". The phone has made more changes." : "."));
    }
    async function run(task) {
      if (busy || !started) return;
      busy = true;
      refresh();
      try { await task(); } catch (err) { report(err); }
      finally { busy = false; refresh(); }
    }
    function allowSwitch() {
      return !dirty() || confirm("Discard unsaved changes to " + (name || sim.profile()) +
        "? Cancel to save or export the SIM first.");
    }
    async function replace(title, data, source) {
      if (!allowSwitch()) return;
      if (data) sim.load(data);
      else sim.create(source);
      bind(title, data);
      if (!sim.pending() && !sim.present()) sim.insert(true);
      notify(title ? "Loaded " + title + "." : "Use Save As to keep this SIM in the browser.");
    }
    async function openChoice() {
      const key = list.value;
      if (key.startsWith("/")) return replace("", legacy.get(key.slice(1)));
      const data = await query(db, cards => cards.get(key));
      if (!data) throw Error("That SIM is no longer available.");
      return replace(key, data);
    }
    function auto() {
      if (!autoPaused && !busy && dirty() && autoSave() && db && (name || defaultCard)) {
        return run(() => save(name ? "" : "My SIM", true));
      }
    }
    find("new").onclick = () => run(() => replace("", null, find("profile").value));
    find("load").onclick = () => run(openChoice);
    find("save").onclick = () => run(() => save(""));
    find("copy").onclick = () => run(() => {
      if (!input.value.trim()) { input.focus(); throw Error("Give the new copy a name."); }
      return save(input.value);
    });
    find("toggle").onclick = () => run(() => {
      sim.insert(!(sim.present() || sim.pending()));
      notify(sim.present() ? "SIM inserted." : "SIM removed. You can still save it.");
    });
    find("import").onclick = () => find("file").click();
    find("file").onchange = e => {
      const file = e.target.files[0];
      e.target.value = "";
      if (!file) return;
      run(async () => {
        if (!file.size || file.size > maxImport) throw Error("Invalid SIM image size");
        const data = new Uint8Array(await file.arrayBuffer());
        await replace("", data);
        if (original === data) input.value = file.name.replace(/\.[^.]*$/, "").slice(0, 64);
      });
    };
    find("export").onclick = () => run(() => {
      const data = sim.save();
      const url = URL.createObjectURL(new Blob([data], { type: "application/octet-stream" }));
      const link = document.createElement("a");
      link.href = url;
      link.download = (name || sim.profile()) + ".d3sim";
      link.click();
      setTimeout(() => URL.revokeObjectURL(url), 5000);
      notify("Export requested. The browser copy is unchanged.");
    });
    // Card names are user input, never handset keystrokes.
    for (const type of ["keydown", "keyup", "keypress"])
      slot.addEventListener(type, event => event.stopPropagation());
    slot.addEventListener("toggle", () => {
      if (slot.open && !busy && db) reloadList().then(refresh, report);
    });
    setInterval(refresh, 500);
    setInterval(auto, 3000);
    document.addEventListener("visibilitychange", () => { if (document.hidden) auto(); });
    window.addEventListener("beforeunload", event => {
      if (!dirty()) return;
      event.preventDefault();
      event.returnValue = true;
    });
    return {
      ready,
      async switchNetwork(network, provider, label, restart) {
        if (!started || busy || !sim.present() || sim.pending())
          throw Error("Wait for the SIM to be ready.");
        if (!db) throw Error("Allow browser storage to save a network SIM.");
        if (!label || label.length > 48 || /[\\/\x00-\x1f]/.test(label) || label.startsWith("."))
          throw Error("Invalid network name.");
        busy = true;
        refresh();
        try {
          const names = await query(db, cards => cards.getAllKeys());
          let title = label;
          for (let i = 2; names.includes(title); ++i) title = label + " (" + i + ")";
          const version = sim.writes();
          const data = sim.networkCopy(network, provider);
          await commit(db, title, data, null);
          displayList([...names, title]);
          if (sim.writes() !== version || !sim.present() || sim.pending())
            throw Error("The SIM changed while saving. Apply again to include the latest changes.");
          restart({ title, data });
        } finally { busy = false; refresh(); }
      },
      boot(mobile, selection) {
        if (selection) {
          sim.load(selection.data);
          bind(selection.title, selection.data);
          list.value = name;
          notify("Using " + name + ". The previous SIM is unchanged.");
        }
        if (!started) {
          started = true;
          if (mobile?.length) {
            legacy.set("Mobile SIM", mobile);
            reloadList().then(refresh, report);
          }
          const old = mobile || legacy.get("Classic SIM");
          try {
            if (startup) {
              sim.load(startup.data);
              bind(startup.title, startup.data);
              list.value = name;
            } else if (autoSave() && old) {
              sim.load(old);
              bind("", old);
              notify("Older SIM loaded. Use Save As for a new copy. Original retained.");
            }
          } catch (err) { report(err); }
          startup = null;
          if (storageError) report(storageError);
        }
        refresh();
      },
      setProvider(value) {
        try {
          sim.setProvider(value);
          notify("Provider name changed on this card. Reinsert it for the phone to read it.");
          refresh();
          return true;
        } catch (err) { report(err); return false; }
      }
    };
  }

  root.DCT3SimCards = { engine, attach, legacyKey };
})(globalThis);
