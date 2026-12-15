// Compose a handset screenshot in the same design coordinates as its input zones.
(function () {
  function roundedRect(ctx, x, y, w, h, radius) {
    if (!radius) { ctx.rect(x, y, w, h); return; }
    if (ctx.roundRect) { ctx.roundRect(x, y, w, h, radius); return; }
    var r = Math.min(radius, w / 2, h / 2);
    ctx.moveTo(x + r, y);
    ctx.arcTo(x + w, y, x + w, y + h, r);
    ctx.arcTo(x + w, y + h, x, y + h, r);
    ctx.arcTo(x, y + h, x, y, r);
    ctx.arcTo(x, y, x + w, y, r);
    ctx.closePath();
  }

  function drawLegends(ctx, def, mask) {
    var glyphs = document.createElement("canvas");
    glyphs.width = def.w;
    glyphs.height = def.h;
    var ink = glyphs.getContext("2d");
    ink.drawImage(mask, 0, 0, def.w, def.h);
    ink.globalCompositeOperation = "source-in";
    ink.fillStyle = def.light || "#ffc24d";
    ink.fillRect(0, 0, def.w, def.h);
    ctx.save();
    ctx.globalCompositeOperation = "screen";
    ctx.filter = "blur(2.4px)";
    ctx.globalAlpha = 0.85;
    ctx.drawImage(glyphs, 0, 0);
    ctx.restore();
    ctx.save();
    ctx.globalCompositeOperation = def.glyphBlend === "normal" ? "source-over" : "screen";
    ctx.drawImage(glyphs, 0, 0);
    ctx.restore();
  }

  function screenshot(def, body, framebuffer, display) {
    var out = document.createElement("canvas");
    out.width = def.w;
    out.height = display.slide ? display.slide.height : def.h;
    var ctx = out.getContext("2d");
    ctx.drawImage(body, 0, 0, def.w, def.h);
    if (display.lamp && display.lamp.naturalWidth) drawLegends(ctx, def, display.lamp);
    var glass = def.lcd;
    ctx.save();
    ctx.translate(glass.left, glass.top);
    if (glass.outline) {
      ctx.clip(new Path2D(glass.outline));
    } else {
      ctx.beginPath();
      roundedRect(ctx, 0, 0, glass.w, glass.h, glass.radius);
      ctx.clip();
    }
    ctx.fillStyle = display.glass;
    ctx.fillRect(0, 0, glass.w, glass.h);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(framebuffer, (glass.w - display.width) / 2, (glass.h - display.height) / 2 + (glass.canvasOffsetY || 0),
                  display.width, display.height);
    ctx.restore();
    if (display.slide && display.slide.image.naturalWidth) {
      ctx.drawImage(display.slide.image, 0, display.slide.offset, def.w, def.h);
    }
    return out;
  }

  window.DCT3ShellRender = { screenshot: screenshot };
})();
