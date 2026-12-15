#!/usr/bin/env python3
"""Compile annotated handset SVGs into the browser registry and SDL artwork/layout."""
import io
import json
import re
from copy import deepcopy
from pathlib import Path
from xml.etree import ElementTree as ET

import gi
from PIL import Image

gi.require_version("GdkPixbuf", "2.0")
from gi.repository import GdkPixbuf

ROOT = Path(__file__).resolve().parents[1]
SHELLS = ROOT / "web/shells"
SVG = "http://www.w3.org/2000/svg"
ET.register_namespace("", SVG)


def raster(root, width, height):
    loader = GdkPixbuf.PixbufLoader.new_with_type("svg")
    loader.set_size(width, height)
    loader.write(ET.tostring(root))
    loader.close()
    _, data = loader.get_pixbuf().save_to_bufferv("png", [], [])
    return Image.open(io.BytesIO(data)).convert("RGBA")


def cubic_nodes(path, scale, origin=(0, 0)):
    """Translate an explicitly closed sequence of absolute cubics to editor nodes."""
    segments = re.fullmatch(r"M([\d.\s-]+)((?:\s*C[\d.\s-]+)+)Z", path.strip())
    if not segments:
        raise ValueError(f"Unsupported key contour: {path}")
    def coords(segment):
        return [round((float(v) - origin[i % 2]) * scale, 2)
                for i, v in enumerate(segment.split())]
    start = coords(segments[1])
    nodes = [start * 3]
    for curve in segments[2].strip().split("C")[1:]:
        ox, oy, ix, iy, x, y = coords(curve)
        nodes[-1][4:] = [ox, oy]
        nodes.append([x, y, ix, iy, x, y])
    if nodes[-1][:2] != start:
        raise ValueError("Close each hit contour with a cubic ending at its first anchor")
    nodes[0][2:4] = nodes.pop()[2:4]
    return nodes


def empty_layers(root):
    return ET.Element(root.tag, root.attrib)


def scanlines(alpha):
    # Produce spans of covered pixel centres. SDL uses these for picking and highlighting.
    from itertools import groupby
    bounds = alpha.getbbox()
    left, top, right, bottom = bounds
    for y in range(top, bottom):
        row = alpha.crop((left, y, right, y + 1)).tobytes()
        x = left
        for covered, group in groupby(row, lambda value: value >= 128):
            end = x + sum(1 for _ in group)
            if covered:
                yield (x, y, end - x)
            x = end


def c_rect(x, y, w, h):
    return "{%d,%d,%d,%d}" % (x, y, w, h)


def design_size(root):
    width = int(root.get("data-design-width", "384"))
    scale = width / float(root.get("width"))
    return width, round(float(root.get("height")) * scale), scale


def colour_variant(root, palette):
    """Apply a finish to a shared moulding without moving any path or changing a mask."""
    result = deepcopy(root)
    result.find(f"{{{SVG}}}title").text = palette["name"]
    for name, colours in palette["gradients"].items():
        gradient = result.find(f".//*[@id='{name}']")
        if gradient is None:
            raise ValueError(f"Unknown gradient {name} for {palette['name']}")
        stops = gradient.findall(f"{{{SVG}}}stop")
        if len(stops) != len(colours):
            raise ValueError(f"Gradient {name} needs {len(stops)} colours")
        for stop, colour in zip(stops, colours):
            stop.set("stop-color", colour)
    accents = palette.get("accents", {})
    matched = set()
    for element in result.iter():
        for attribute in ("fill", "stroke"):
            colour = element.get(attribute)
            if colour in accents:
                matched.add(colour)
                element.set(attribute, accents[colour])
    if matched != set(accents):
        raise ValueError(f"Unused accent colours in {palette['name']}: {set(accents) - matched}")
    return result


def build_shared_front(source, base):
    """Apply a variant's authored finish and printed parts to its base handset."""
    variant = ET.parse(source).getroot()
    root = ET.parse(base).getroot()
    for name in ("width", "height", "viewBox"):
        if name in variant.attrib:
            root.set(name, variant.attrib[name])
    root.find(f"{{{SVG}}}title").text = variant.find(f"{{{SVG}}}title").text
    accents = {}
    for change in variant:
        if change.tag == f"{{{SVG}}}title":
            continue
        if change.tag == f"{{{SVG}}}metadata":
            accents = json.loads(change.text)
            continue
        ident = change.attrib["id"]
        matches = [(parent, element) for parent in root.iter() for element in parent
                   if element.get("id") == ident]
        if len(matches) != 1:
            raise ValueError(f"{source}: expected one base part with id {ident}")
        parent, original = matches[0]
        index = list(parent).index(original)
        parent.remove(original)
        parent.insert(index, deepcopy(change))
    for element in root.iter():
        for key in ("fill", "stroke", "stop-color", "data-light", "data-lit", "data-ink"):
            colour = element.get(key)
            if colour in accents:
                element.set(key, accents[colour])
    root.insert(0, ET.Comment(f" Generated from {base.parent.name}/handset.svg and {source.parent.name}/variant.svg. "))
    ET.indent(root)
    ET.ElementTree(root).write(source.with_name("handset.svg"), encoding="utf-8", xml_declaration=True)
    return root


def split_cover(root, source, width, height, scale, origin=(0, 0)):
    """Export the moving cover and leave the fixed housing in root."""
    cover = root.find("./*[@id='slide-cover']")
    if cover is None:
        return None
    path = cover.find(".//*[@id='slide-handle']").attrib["d"]
    travel = round(float(cover.attrib["data-slide-travel"]) * scale)
    closed = round(float(cover.attrib["data-closed-height"]) * scale)
    if travel <= 0 or abs(height - closed - travel) > 1:
        raise ValueError(f"{source}: closed height plus cover travel must span the canvas")
    root.remove(cover)
    moving = empty_layers(root)
    moving.append(deepcopy(root.find(f"{{{SVG}}}defs")))
    moving.append(cover)
    for tree, name in [(root, "fixed.svg"), (moving, "cover.svg")]:
        ET.ElementTree(tree).write(source.with_name(name), encoding="utf-8", xml_declaration=True)
    raster(moving, width * 2, height * 2).save(source.with_name("cover.png"))
    handle = empty_layers(root)
    ET.SubElement(handle, f"{{{SVG}}}path", d=path)
    spans = list(scanlines(raster(handle, width, height).getchannel("A")))
    covered = [e.attrib["data-key"] for e in root.findall(".//*[@data-under-slide='true']")]
    if not covered:
        raise ValueError(f"{source}: identify the keys under the slide")
    nodes = cubic_nodes(path, scale, origin)
    outline = f"M {nodes[0][0]} {nodes[0][1]}"
    for i, node in enumerate(nodes):
        end = nodes[(i+1) % len(nodes)]
        outline += " C " + " ".join(str(v) for v in node[4:] + end[2:4] + end[:2])
    return dict(travel=travel, closedH=closed, outline=outline+" Z", keys=covered), spans


def key_enum(key):
    names = {"*": "STAR", "#": "HASH", "wheelup": "WHEEL_UP",
             "wheeldown": "WHEEL_DOWN", "wheelpress": "WHEEL_PRESS"}
    return "KK_" + names.get(key, key.upper())


def compile_shell(source, palettes):
    model = source.parent.name
    root = ET.parse(source).getroot()
    width, height, scale = design_size(root)
    asset = f"shells/{model}/"
    origin = tuple(map(float, root.attrib["viewBox"].split()[:2]))
    slide = split_cover(root, source, width, height, scale, origin)
    # Text and gradients are baked at 2x design size for SDL's texture renderer.
    raster(root, width * 2, height * 2).save(source.with_name("body.png"))
    glyphs = empty_layers(root)
    for group in root.iter():
        if group.get("data-backlit") == "true":
            glyphs.append(deepcopy(group))
    mask = raster(glyphs, width * 2, height * 2).getchannel("A")
    white = Image.new("RGBA", mask.size, "white")
    white.putalpha(mask)
    white.save(source.with_name("legends.png"))

    panel = root.find(".//*[@id='lcd']")
    glass = empty_layers(root)
    glass.append(deepcopy(panel))
    alpha = raster(glass, width * 2, height * 2).getchannel("A")
    left, top, right, bottom = alpha.getbbox()
    x, y = left // 2, top // 2
    w, h = (right+1)//2 - x, (bottom+1)//2 - y
    glass_mask = Image.new("RGBA", (2*w, 2*h), "white")
    glass_mask.putalpha(alpha.crop((2*x, 2*y, 2*(x+w), 2*(y+h))))
    glass_mask.save(source.with_name("glass.png"))
    # CSS path coordinates are local to the glass element.
    nodes = cubic_nodes(panel.attrib["d"], scale, origin)
    def local(px, py):
        return f"{px-x:.2f} {py-y:.2f}"
    outline = "M" + local(*nodes[0][:2])
    for i, node in enumerate(nodes):
        end = nodes[(i+1) % len(nodes)]
        outline += " C" + " ".join([local(*node[4:]), local(*end[2:4]), local(*end[:2])])
    cw = round(float(panel.attrib["data-canvas-width"]) * scale)
    ch = round(float(panel.attrib["data-canvas-height"]) * scale)
    lcd = dict(left=x, top=y, w=w, h=h, outline=outline+" Z", canvasW=cw, canvasH=ch)
    # The active rows can sit above or below the centre of a shaped cover glass.
    dy = round(float(panel.get("data-canvas-offset-y", 0)) * scale)
    if dy:
        lcd["canvasOffsetY"] = dy
    zones = []
    native_zones = []
    spans = []
    for elem in root.findall(".//*[@data-key]"):
        key = elem.attrib["data-key"]
        path = elem.attrib["d"]
        zone = dict(key=key, path=cubic_nodes(path, scale, origin))
        if elem.get("data-label"):
            zone["label"] = elem.attrib["data-label"]
        zones.append(zone)
        layer = empty_layers(root)
        ET.SubElement(layer, f"{{{SVG}}}path", d=path)
        alpha = raster(layer, width, height).getchannel("A")
        x0, y0, x1, y1 = alpha.getbbox()
        index = len(spans)
        spans.extend(scanlines(alpha))
        rect = c_rect(x0, y0, x1 - x0, y1 - y0)
        native_zones.append(f"    {{{key_enum(key)}, {rect}, spans_{model}+{index}, {len(spans)-index}}},")
    config = dict(img=asset+"handset.svg", mask=asset+"legends.png", w=width, h=height,
                  lcd=lcd, lcdColor=panel.attrib["fill"], lcdColorLit=panel.attrib["data-lit"],
                  pixelColor=panel.attrib["data-ink"], lcdLightSource="lcd",
                  light=root.attrib["data-light"], glyphBlend="normal", zones=zones)
    slide_ref = "NULL"
    if slide:
        details, cover_rows = slide
        config["img"] = asset+"fixed.svg"
        config["slide"] = dict(details, img=asset+"cover.svg")
        cover_start = len(spans)
        spans.extend(cover_rows)
        slide_ref = f"&slide_{model}"
    source.with_name("shell.js").write_text(
        "// Generated from handset.svg by tools/generate_handset_shells.py\n"
        + f'registerShell("{model}", ' + json.dumps(config, separators=(",", ":")) + ");\n")
    native = [f"static const ShellSpan spans_{model}[] = {{"]
    for i in range(0, len(spans), 6):
        native.append("    " + ", ".join("{%d,%d,%d}" % span for span in spans[i:i+6]) + ",")
    native.extend(["};", f"static const ShellZone zones_{model}[] = {{", *native_zones, "};"])
    content = c_rect(x+(w-cw)//2, y+(h-ch)//2+dy, cw, ch)
    if slide:
        keys = ", ".join(key_enum(k) for k in details["keys"])
        native.append(f"static const KeyId covered_{model}[] = {{{keys}}};")
        native.append(f'static const ShellSlideDef slide_{model} = {{"web/{asset}cover.png", '
                      f'{details["travel"]}, spans_{model}+{cover_start}, {len(cover_rows)}, '
                      f'covered_{model}, {len(details["keys"])}}};')
    finishes = [model]
    for path, palette in palettes:
        variant = path.parent.name
        finish = colour_variant(root, palette)
        finish_svg = path.with_name("finish.svg")
        finish_tree = ET.ElementTree(finish)
        ET.indent(finish_tree)
        finish_tree.write(finish_svg, encoding="utf-8", xml_declaration=True)
        raster(finish, width * 2, height * 2).save(path.with_name("body.png"))
        # The zone editor can modify an individual model's arrays and LCD object.
        path.with_name("shell.js").write_text(
            f"// Generated from {model}/handset.svg and {variant}/palette.json.\n"
            + "(function () {\n"
            + f'  const shell = JSON.parse(JSON.stringify(window.DCT3_SHELLS["{model}"]));\n'
            + f'  shell.img = "shells/{variant}/finish.svg";\n'
            + f'  registerShell("{variant}", shell);\n'
            + "})();\n")
        finishes.append(variant)

    entries = [
        (f'    {{"{name}", "web/shells/{name}/body.png", "web/{asset}legends.png", "web/{asset}glass.png", '
         f'{width}, {height}, {c_rect(x,y,w,h)}, {content}, zones_{model}, {len(zones)}, '
         f'0x{root.attrib["data-light"][1:]}, 0x{panel.attrib["fill"][1:]}, '
         f'0x{panel.attrib["data-lit"][1:]}, 0x{panel.attrib["data-ink"][1:]}, {slide_ref}}},')
        for name in finishes
    ]
    return native, entries


def photo_zone_layer(root, zone):
    path = zone.get("path")
    layer = empty_layers(root)
    if path:
        commands = [f"M {path[0][0]} {path[0][1]}"]
        for i, node in enumerate(path):
            following = path[(i+1) % len(path)]
            commands.append("C " + " ".join(map(str, node[4:6]+following[2:4]+following[:2])))
        ET.SubElement(layer, f"{{{SVG}}}path", d=" ".join(commands)+" Z")
        return layer
    x, y, w, h = (zone[key] for key in ("left", "top", "w", "h"))
    radius = zone.get("r", "50%")
    if radius == "50%":
        ET.SubElement(layer, f"{{{SVG}}}ellipse", cx=str(x+w/2), cy=str(y+h/2), rx=str(w/2), ry=str(h/2))
        return layer
    values = [float(v.removesuffix("px")) for v in radius.split()]
    if len(values)==1:
        values *= 4
    tl, tr, br, bl = values
    scale = min([1] + [side / pair for side,pair in (
        (w,tl+tr),(w,bl+br),(h,tl+bl),(h,tr+br)) if pair])
    tl, tr, br, bl = [r*scale for r in values]
    right, bottom = x+w,y+h
    outline = (f"M{x+tl} {y} H{right-tr} A{tr} {tr} 0 0 1 {right} {y+tr} "
               f"V{bottom-br} A{br} {br} 0 0 1 {right-br} {bottom} "
               f"H{x+bl} A{bl} {bl} 0 0 1 {x} {bottom-bl} "
               f"V{y+tl} A{tl} {tl} 0 0 1 {x+tl} {y} Z")
    ET.SubElement(layer, f"{{{SVG}}}path", d=outline)
    return layer


def compile_photo(source):
    """Keep the original photo, glyph mask and calibrated controls as a second appearance."""
    model = source.parent.name
    config = json.loads(source.read_text())
    config["lcdLightSource"] = "lcd"
    panel = ET.parse(source.with_name("handset.svg")).find(".//*[@id='lcd']")
    for name, attr in (("lcdColor","fill"),("lcdColorLit","data-lit"),("pixelColor","data-ink")):
        config.setdefault(name,panel.attrib[attr])
    source.with_name("photo.js").write_text(
        "// Generated from photo.json by tools/generate_handset_shells.py\n"
        + f'window.DCT3_PHOTO_SHELLS["{model}"] = '
        + json.dumps(config,separators=(",",":")) + ";\n"
    )
    width,height = config["w"],config["h"]
    root = ET.Element(f"{{{SVG}}}svg", width=str(width), height=str(height))
    name = f"photo_{model}"
    spans, zones = [], []
    for zone in config["zones"]:
        alpha = raster(photo_zone_layer(root, zone),width,height).getchannel("A")
        x,y,r,b = alpha.getbbox()
        first = len(spans)
        spans.extend(scanlines(alpha))
        rect = c_rect(x,y,r-x,b-y)
        zones.append(f"    {{{key_enum(zone['key'])}, {rect}, spans_{name}+{first}, {len(spans)-first}}},")
    lines = [f"static const ShellSpan spans_{name}[] = {{"]
    for i in range(0,len(spans),6):
        lines.append("    " + ", ".join("{%d,%d,%d}" % span for span in spans[i:i+6]) + ",")
    lines.extend(["};",f"static const ShellZone zones_{name}[] = {{",*zones,"};"])
    lcd = config["lcd"]
    x,y,w,h = (lcd[k] for k in ("left","top","w","h"))
    cw,ch = lcd["canvasW"],lcd["canvasH"]
    # Use the existing rounded glass texture at the original photo's LCD position.
    box = c_rect(x,y,w,h)
    canvas = c_rect(x+(w-cw)//2,y+(h-ch)//2,cw,ch)
    body,mask = config["img"],config["mask"]
    colors = ", ".join("0x"+config[k][1:] for k in ("light","lcdColor","lcdColorLit","pixelColor"))
    entry = (f'    {{ "{model}", "web/{body}", "web/{mask}", "web/shells/{model}/glass.png", '
             f'{width}, {height}, {box}, {canvas}, zones_{name}, {len(zones)}, {colors}, NULL}},')
    return lines,entry


def write_photo_headers(geometry_dir):
    comment = "// Generated by tools/generate_handset_shells.py"
    includes, entries = [], []
    for source in sorted(SHELLS.glob("*/photo.json")):
        declarations, entry = compile_photo(source)
        filename = f"photo_{source.parent.name}.h"
        (geometry_dir / filename).write_text("\n".join([comment, *declarations, ""]))
        includes.append(f'#include "{filename}"')
        entries.append(entry)
    (geometry_dir / "photos.h").write_text("\n".join(
        [comment, *includes, "static const ShellDef SHELL_PHOTOS[] = {", *entries, "};", ""]
    ))


if __name__ == "__main__":
    header = ["// Generated by tools/generate_handset_shells.py"]
    geometry_dir = ROOT / "tools/handset_shells"
    geometry_dir.mkdir(exist_ok=True)
    entries = []
    palettes = {}
    for path in sorted(SHELLS.glob("*/palette.json")):
        palette = json.loads(path.read_text())
        palettes.setdefault(palette["base"], []).append((path, palette))
    for source in sorted(SHELLS.glob("*/variant.svg")):
        donor = ET.parse(source).getroot().attrib["data-base"]
        build_shared_front(source, SHELLS / donor / "handset.svg")
    for svg in sorted(SHELLS.glob("*/handset.svg")):
        declarations, models = compile_shell(svg, palettes.pop(svg.parent.name, []))
        geometry = geometry_dir / f"{svg.parent.name}.h"
        geometry.write_text("\n".join([header[0], *declarations, ""]))
        header.append(f'#include "handset_shells/{geometry.name}"')
        entries.extend(models)
    if palettes:
        raise ValueError(f"Missing base handset SVG for {sorted(palettes)}")
    header.extend(["static const ShellDef SHELLS[] = {", *entries, "};", ""])
    write_photo_headers(geometry_dir)
    header.extend(['#include "handset_shells/photos.h"', ""])
    (ROOT / "tools/handset_shells.h").write_text("\n".join(header))
