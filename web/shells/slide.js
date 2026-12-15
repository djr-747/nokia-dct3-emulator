// Drag or activate the physical cover. All lengths use the handset's design coordinates.
(function () {
  "use strict";
  function attach(root, def, setSwitch, releaseKey) {
    if (!def.slide) return;
    const slide = def.slide;
    const art = document.createElement("img");
    art.src = (window.DCT3_SHELL_PREFIX || "") + slide.img;
    art.alt = "";
    art.draggable = false;
    art.style.cssText = "position:absolute;inset:0;width:100%;height:100%;pointer-events:none;z-index:6";
    const handle = document.createElement("button");
    handle.type = "button";
    handle.className = "shell-slide-handle";
    handle.style.cssText = "position:absolute;inset:0;width:100%;height:100%;border:0;padding:0;background:transparent;touch-action:none;cursor:grab;z-index:6";
    handle.style.clipPath = 'path("' + slide.outline + '")';
    root.append(art, handle);
    const zones = new Map(Array.from(root.querySelectorAll(".shell-zone"), z => [z.dataset.key,z]));
    let open = false, offset = 0, pointer = null, start = 0, moved = false;

    function position(value) {
      offset = Math.min(slide.travel, Math.max(0,value));
      art.style.transform = handle.style.transform = "translateY(" + offset + "px)";
    }
    function settle(value) {
      const changed = open !== value;
      open = value;
      position(open ? slide.travel : 0);
      handle.style.cursor = "grab";
      handle.setAttribute("aria-expanded", String(open));
      handle.setAttribute("aria-label", open ? "Close keypad cover" : "Open keypad cover");
      for (const key of slide.keys) {
        const zone = zones.get(key);
        if (changed && !open && zone && zone.classList.contains("active")) releaseKey(key,false);
        if (zone) zone.disabled = !open;
      }
      if (changed && setSwitch) setSwitch(open);
    }
    function move(e) {
      const scale = root.getBoundingClientRect().width / def.w;
      const delta = (e.clientY-start)/scale;
      if (Math.abs(e.clientY-start) >= 4) moved = true;
      position((open ? slide.travel : 0) + delta);
    }
    handle.addEventListener("pointerdown", e => {
      if (e.button !== 0 || pointer !== null) return;
      pointer = e.pointerId;
      start = e.clientY;
      moved = false;
      handle.setPointerCapture(pointer);
      handle.style.cursor = "grabbing";
      e.preventDefault();
    });
    handle.addEventListener("pointermove", e => { if (e.pointerId === pointer) move(e); });
    handle.addEventListener("pointerup", e => {
      if (e.pointerId !== pointer) return;
      move(e);
      pointer = null;
      settle(moved ? offset*2 >= slide.travel : !open);
    });
    function cancel(e) {
      if (e.pointerId !== pointer) return;
      pointer = null;
      settle(open);
    }
    handle.addEventListener("pointercancel", cancel);
    handle.addEventListener("lostpointercapture", cancel);
    // Native button activation also supports keyboard and assistive technology.
    handle.addEventListener("click", e => { if (e.detail === 0) settle(!open); });
    for (const event of ["keydown","keyup"]) handle.addEventListener(event, e => {
      if (e.key === " " || e.key === "Enter") e.stopPropagation();
    });
    root.handsetSlide = {
      blocks: key => !open && slide.keys.includes(key),
      sync: () => { if (setSwitch) setSwitch(open); },
      screenshot: () => ({image:art, offset:offset, height:slide.closedH+Math.ceil(offset)})
    };
    settle(false);
  }
  window.DCT3ShellSlide = {attach};
})();
