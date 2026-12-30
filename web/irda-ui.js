// A local infrared contact peer shared by the two browser layouts.
// Only an active transfer owns the port. No files leave the tab.
(function () {
  "use strict";

  function bind(mod) {
    const tray = document.getElementById("irda");
    if (!tray) return { reset() {}, pump() {} };
    tray.insertAdjacentHTML("beforeend", `
      <div class="irda-fields">
        <small>Exchange one contact at a time. Files stay on this device.</small>
        <button type="button" data-ir="send">Send to phone…</button>
        <input type="file" data-ir="file" accept=".vcf,text/vcard,text/x-vcard" hidden>
        <button type="button" data-ir="listen">Receive from phone</button>
        <output data-ir="status" role="status"></output>
        <button type="button" data-ir="stop" hidden>Cancel</button>
        <a data-ir="save" download="contact.vcf" hidden>Download contact.vcf</a>
      </div>`);
    const get = key => tray.querySelector('[data-ir="' + key + '"]');
    const send = get("send"), listen = get("listen"), file = get("file");
    const stop = get("stop"), status = get("status"), save = get("save");
    let port, peer, pending, complete;

    function busy(active) {
      send.disabled = listen.disabled = active;
      stop.hidden = !active;
    }

    function forget() {
      if (!save.hidden) URL.revokeObjectURL(save.href);
      save.removeAttribute("href");
      save.hidden = true;
    }

    function finish(text) {
      pending = peer = complete = null;
      try {
        port?.close();
        port = null;
      } catch (error) {
        text = error.message;
      }
      busy(false);
      status.textContent = text;
    }

    function reset(running) {
      finish("");
      forget();
      tray.hidden = !running || !window.DCT3IrdaPort.available(mod);
      if (tray.hidden) tray.open = false;
    }

    function receiveHint() {
      const model = mod.cwrap("dct3_web_model", "string", [])();
      const digits = { "5210": "8", "8855": "8", "6250": "1 then 2" }[model] || "9";
      return "Waiting for infrared. Press Menu then " + digits + " on the phone.";
    }

    function start(card) {
      try {
        peer = new window.DCT3Irda.Peer({ notify(event) {
          if (card) {
            if (event.type === "connected")
              status.textContent = "Sending at " + event.rate + " bit/s…";
            if (event.type === "complete")
              complete = "Card sent. Choose Save on the phone to keep it.";
          } else if (event.type === "card") {
            forget();
            save.href = URL.createObjectURL(new Blob([event.bytes], { type: "text/vcard" }));
            save.hidden = false;
            complete = "Contact received.";
          }
        }});
        if (card) peer.send(card);
        port = window.DCT3IrdaPort.open(mod);
        busy(true);
        status.textContent = card
          ? receiveHint()
          : "Listening. Choose a contact on the phone and select Send via IR.";
      } catch (error) {
        finish(error.message);
      }
    }

    // Activating a tray control must not also press the phone's soft key.
    tray.addEventListener("keydown", event => {
      if (event.key === "Enter" || event.key === " ") event.stopPropagation();
    });
    send.onclick = () => file.click();
    file.onchange = async () => {
      const source = file.files[0];
      file.value = "";
      if (!source || tray.hidden || peer || pending) return;
      if (source.size > window.DCT3Irda.MAX_CARD) return finish("Choose a vCard up to 4 KiB.");
      pending = source;
      busy(true);
      try {
        const bytes = new Uint8Array(await source.arrayBuffer());
        // The user can cancel or replace the handset while a file is loading.
        if (pending === source) {
          pending = null;
          start(bytes);
        }
      } catch (error) {
        if (pending === source) finish(error.message);
      }
    };
    listen.onclick = () => start(null);
    stop.onclick = () => finish("Transfer cancelled.");

    function pump() {
      if (!peer) return;
      try {
        peer.pump(port, mod._dct3_web_cycles() / 13000);
        // Let the decoder finish this burst before releasing the port.
        if (complete) finish(complete);
      } catch (error) {
        finish(error.message);
      }
    }

    return { reset, pump };
  }
  window.DCT3IrdaUI = { bind };
})();
