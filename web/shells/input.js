// Shared host-key bindings for model-specific handset controls.
(function () {
  const special = {
    " ": "space", Shift: "shift", Control: "chr", F5: "chr",
    ",": "comma", ".": "dot", ";": "colon", ":": "colon",
    "/": "slash", "?": "question", "*": "*",
    F6: "radio", F7: "player", PageUp: "volup", PageDown: "voldown",
    AudioVolumeUp: "volup", AudioVolumeDown: "voldown"
  };
  function hostKey(key) {
    if (/^[a-z]$/i.test(key)) return key.toUpperCase();
    if (/^[0-9]$/.test(key)) return key;
    return Object.hasOwn(special, key) ? special[key] : undefined;
  }
  // The narrow star seat has two raw codes. Sample Shift at press time so
  // releasing it before the seat still sends the matching release edge.
  function starLatch() {
    let pressed = null;
    return function (label, down, shifted) {
      if (label !== "*") return label;
      if (down && pressed === null) pressed = shifted ? "plus" : "*";
      const sent = pressed || "*";
      if (!down) pressed = null;
      return sent;
    };
  }
  // A handset switch stays down until its last host key or pointer lets go.
  const contacts = new Map();
  const buttonContacts = new WeakMap();
  function releaseContact(label, fallback) {
    const contact = contacts.get(label);
    contacts.delete(label);
    if (contact) contact.send(label, false);
    else if (fallback) fallback(label, false);
  }
  function setContact(label, source, down, send) {
    const contact = contacts.get(label);
    if (down) {
      if (contact) contact.sources.add(source);
      else if (send(label, true) !== false) contacts.set(label, {sources:new Set([source]), send});
    } else if (contact && contact.sources.delete(source) && !contact.sources.size) {
      releaseContact(label);
    }
  }
  function bindPointer(button, label, send, pressedClass) {
    function display(key, down) {
      if (send(key, down) === false) return false;
      if (pressedClass) button.classList.toggle(pressedClass, down);
    }
    buttonContacts.set(button, {label, send:display});
    function change(event) {
      event.preventDefault();
      setContact(label, event.pointerId, event.type === "pointerdown", display);
    }
    for (const type of ["pointerdown", "pointerup", "pointerleave", "pointercancel"])
      button.addEventListener(type, change);
  }
  // A reboot can replace the button before its pointer comes up.
  function pointerReleased(event) {
    for (const label of contacts.keys()) setContact(label, event.pointerId, false);
  }
  window.addEventListener("pointerup", pointerReleased);
  window.addEventListener("pointercancel", pointerReleased);
  // Track physical keys separately when two shortcuts share a handset switch.
  const held = new Map();
  function release(code) {
    const entry = held.get(code);
    if (!entry) return;
    clearTimeout(entry.timer);
    held.delete(code);
    setContact(entry.label, code, false);
  }
  function releaseAll() {
    for (const code of held.keys()) release(code);
    for (const label of contacts.keys()) releaseContact(label);
  }
  let bootNumber = 0;
  function deferKeyRelease(callback, delay) {
    const boot = bootNumber;
    setTimeout(() => { if (boot === bootNumber) callback(); }, delay);
  }
  function resetForBoot() {
    releaseAll();
    bootNumber++;
  }
  function bindKeyboard(resolve, send) {
    const autorepeatMs = 90;

    window.addEventListener("keydown", e => {
      // Enter and Space operate the focused handset button, including its power circuit.
      const focused = (e.key === "Enter" || e.key === " ") && buttonContacts.get(e.target);
      const label = focused ? focused.label : resolve(e);
      if (!label) return;
      e.preventDefault();
      const code = e.code || e.key;
      const entry = held.get(code);
      if (entry) {
        clearTimeout(entry.timer);
        return;
      }
      if (e.repeat) return;
      setContact(label, code, true, focused ? focused.send : send);
      // Power can boot synchronously. Remember its host key on the new handset.
      held.set(code, {label, timer: 0});
    });
    window.addEventListener("keyup", e => {
      const code = e.code || e.key;
      const entry = held.get(code);
      if (!entry) return;
      e.preventDefault();
      // X11 may emit a release/press pair on each repeat tick.
      clearTimeout(entry.timer);
      entry.timer = setTimeout(() => release(code), autorepeatMs);
    });
    window.addEventListener("blur", releaseAll);
    document.addEventListener("visibilitychange", () => {
      if (document.hidden) releaseAll();
    });
  }
  function modelKey(family, key, shell) {
    if (family === 4) return hostKey(key);
    if (family === 3) {
      if (key === "ArrowUp") return "wheelup";
      if (key === "ArrowDown") return "wheeldown";
      if (key === "F5") return "wheelpress";
    }
    const label = special[key];
    if ((label === "volup" || label === "voldown") && shell &&
        shell.zones.some(zone => zone.key === label)) return label;
  }
  window.DCT3ShellInput = { hostKey5510: hostKey, modelKey, starLatch, bindKeyboard, bindPointer, releaseContact, deferKeyRelease, resetForBoot };
})();
