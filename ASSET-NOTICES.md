# Asset notices

The [four Nokia 5510 demo songs](assets/5510/CREDITS.md) are supplied
under individual Creative Commons licences. Their credits include source
links, attribution and details of the audio conversion. Keep those credits
with the tracks. The emulator builds the music storage on your computer
using separately supplied Nokia service files.

The README screenshots are project captures of the emulator running Nokia
handset firmware. They show the handset UI and the emulator controls. Rights
in the original handset UI remain with their respective holders.

The original 3310, 3410 and 5210 photographic shells and their glyph masks
are optional local assets. The distributed shell artwork uses the vector
designs and corresponding generated textures. The archive preserves the
original photographs for private reference and local use.

The Android launcher WEBPs match the previously published project assets at
revision `2b4c10ffd6b22a2d021c7f515f27ceb2fb6c78cd`. Their original image
source and licence were not separately established.

The 3310 vector handset and its generated SDL textures are project artwork.
The design was checked against the original dark-blue project photograph and
Multicherry’s grey NHM-5 handset photographs, licensed CC BY-SA 4.0. The dial
legends include outlines sized from Liberation Sans Bold. [Front and related views](https://commons.wikimedia.org/wiki/File:Nokia_3310_grey_front.jpg)

The silver Nokia 3330 uses the same vector moulding as the 3310. Its separate
palette was checked against LucaLuca’s photograph of the NHM-6. The photo is
available under CC BY-SA 3.0 or GFDL 1.2 or later. [Silver Nokia 3330](https://commons.wikimedia.org/wiki/File:Nokia.3330.jpg)

The 5510 Melody Blue drawing and its generated textures use editable vector
paths. The keyboard legends use outlines sized from Liberation Sans Bold.
The split keymat follows the Club Nokia 2001/4 front photograph on page 10.
The four lower-edge caps were measured in the museum's orthogonal edge view.
Only the project drawing and derived textures accompany the emulator.
[Club Nokia, p. 10](https://www.mobilgyujtemeny.hu/letolt/Club%20Nokia%20magazin/club_nokia_magazin_2001-04_hun.pdf#page=10) · [Mobile Phone Museum](https://www.mobilephonemuseum.com/phone-detail/nokia-5510)

The Gradle wrapper JAR matches Gradle's official 9.0.0/9.1.0 wrapper checksum;
the configured Gradle distribution is separately pinned to 9.5.0. Its Apache
licence is retained inside the archive and in `android/gradle/wrapper/LICENSE`.

Public audio probes are newly generated mathematical signals under the
project's GPLv2 terms. They contain no recordings or imported conformance
vectors. See `tests/fixtures/gsm-fr-audio/README.md` and `provenance.json`.

The I²C EEPROM userdata templates in `src/models/eeprom_blobs.c` are retained
at the owner's direction as device defaults. Earlier public releases included
them under `src/mad2/ext_eeprom_blobs.c`. Four payloads match that release;
the 5110 template includes later device-state corrections. The release policy
pins each decoded array separately. This retention does not grant new rights
to third-party data or permit unrelated handset dumps in the repository.

The generated `web/dct3.wasm` contains emulator code and those same compiled-in
I²C userdata templates. Publication rebuilds JavaScript and WASM twice from
fresh object directories, requires byte-identical outputs, and checks the
complete userdata payloads in initialized WASM memory. The content policy pins
the resulting artifact and the individually verified version-text matches.
The module smoke test checks that no handset or DSP image files are bundled.
Source and dependency licences apply; see `LICENSE` and the retained notices
under `third_party/`.

The 5210 profile also carries 140 bytes of factory audio record defaults for
flash-backed store-A fields `0301`/`0302`, added at the owner's request to
initialize erased audio settings during boot. These are same-model calibration
userdata, excluding identity, executable code and the surrounding EEPROM image.
The record-pair SHA-256 is
`f57b4b73a10cd0fc4804cbf5a0939c458da283497487f6da64a1b9be197ce728`.
Populated calibration data is preserved. This does not authorize distributing
handset firmware or complete flash-backed EEPROM images.

The turquoise Nokia 3410 drawing was checked against the existing project
front photograph and photos of NHM-2 handsets. Dial legend outlines were
sized from Liberation Serif Bold. [Museum reference](https://www.mobilephonemuseum.com/phone-detail/nokia-3410) · [Raimond Spekking, upper edge, CC BY-SA 4.0](https://commons.wikimedia.org/wiki/File:Nokia_3410,_Model_NHM-2NX-91705.jpg)

The blue and silver 3350 shell uses original vector paths for the handset, key caps and legends. The dial legends, call icons and scroll arrows follow the printed forms on the photographed 3350. Gough Lui’s photographed handset and Nokia’s Asia Pacific launch slide provided the design references. [Gough Lui’s 3350](https://goughlui.com/2022/12/29/tech-flashback-teardown-nokia-3350-gsm-mobile-phone-w-direct-ringtone-recordings/) · [Nokia launch presentation, page 10](https://media.corporate-ir.net/media_files/nys/nok/video/alahuhta.pdf#page=10)

The orange 5210 shell and textures are original project artwork based on the existing front photograph, the Mobile Phone Museum’s handset and Aladdin80’s working display photograph. The project’s individual vector legends and the recessed chrome rocker follow the stock and museum fronts. An oblique photograph provides a second view of the key rims. [The Nokia Collection](https://nokiacollection.com/phone/nokia-5210/) [Mobile Phone Museum](https://www.mobilephonemuseum.com/phone-detail/5210) · [Aladdin80’s 5210, public domain](https://commons.wikimedia.org/wiki/File:Nokia_5210.jpg)

The 8850 uses one original drawing for the fixed shell and sliding cover. Liberation Sans Bold supplies the dial legend outlines. The front and open/closed geometry follow the silver museum handset. The user guide identifies the side controls. [Mobile Phone Museum](https://www.mobilephonemuseum.com/phone-detail/8850) · [Nokia 8850 user guide, p. 12](https://www.telefonguru.hu/manuals/nokia_8850_en.pdf#page=12)

The blue Nokia 8855 shell, slide surfaces and Latin key legends are original vector artwork. The numeric and Latin legends use Liberation Sans Bold outlines measured against the open handset. Photos of the same museum handset open and closed supplied the body and travel landmarks. The screen on a working handset supplied the dot calibration. [Nokia Museum](https://www.nokiamuseum.net/nokia-8855---2001) · [Working device and owner’s guide](https://www.mobile01.com/topicdetail.php?f=122&t=2263073)

The 8890 uses project vector outlines fitted to the warm silver NSB-6 in closed and open positions. Its dial legends use Liberation Sans Bold. [Mobile Phone Museum](https://www.mobilephonemuseum.com/phone-detail/nokia-8890)

The original indigo Nokia 8210 vector and textures use the museum front for registration, Nokia’s guide for the top and side controls and the separately registered blue handset for its numeric mould and control shapes. [Mobile Phone Museum](https://www.mobilephonemuseum.com/phone-detail/nokia-8210) · [Nokia 8210 user guide, p. 11](https://www.telefonguru.hu/manuals/nokia_8210_en.pdf#page=11)

The revised 8210 keypad also uses the photographed blue handset from [The Nokia Collection](https://nokiacollection.com/phone/nokia-8210/) to check cap contours, printed markings and rocker relief. The letter groups use Liberation Sans outlines sized against the photograph.

The white and teal 3315 uses original geometry and keypad outlines. The MOTAT front photo and the Nokia Museum red handset informed its front and key geometry. The original numeric mould follows the 3410. The [NokiaVerse handset](https://www.nokiaverse.com/phone/nokia-3315) provided the dial lettering. The red Nokia Museum handset supplied the intact Shift arrow. [MOTAT collection](https://motat.nz/explore/stories/a-history-of-mobile-phones/) · [Nokia Museum](https://www.nokiamuseum.net/nokia-3315---2002)

The red 8290 finish uses the original project 8210 drawing. Nokia’s FCC filing supplies the physical comparison. [NSB-7 external photographs](https://fccid.io/LJPNSB-7/External-Photos/External-Photos-93369.pdf)

The silver 8250 is original project vector artwork. Its editable dial lettering and cap geometry use the rectified [NokiaVerse silver handset](https://www.nokiaverse.com/phone/nokia-8250) and the straight-on teardown. The BugWorkShop teardown and Nokia guide supplied the front and control references. [BugWorkShop teardown](https://bugworkshop.blogspot.com/2020/08/nokia8250.html) · [Nokia 8250 user guide](https://altehandys.de/downloads/man-no-8250.pdf#page=12)

The iridescent 7110 uses original editable handset and microphone-cover outlines. The front views from the Mobile Phone Museum establish both cover positions. Dial legends use Liberation Sans Bold outlines. [Mobile Phone Museum](https://www.mobilephonemuseum.com/phone-detail/nokia-7110) · [Nokia 7110 display specification, p. 17](https://www.filibeto.org/mobile/files/sservice_dev_guide.pdf#page=17)

The original chrome 8810 handset and slide use the museum’s open and closed handset photos. The keypad uses Liberation Sans Bold outlines. [Museum gallery](https://www.mobilephonemuseum.com/phone-detail/8810) · [Nokia 8810 user guide](https://www.telefonguru.hu/manuals/nokia_8810_en.pdf#page=10)

The graphite 6130 uses original editable artwork, a separately fitted antenna and body, and Liberation Sans Bold keypad legends. [Mobile Phone Museum](https://www.mobilephonemuseum.com/phone-detail/nokia-6130)

The blue 6150 uses original editable artwork, a separately fitted antenna and body, and Liberation Sans Bold keypad legends. [Mobile Phone Museum](https://www.mobilephonemuseum.com/phone-detail/nokia-6150)

Original Nokia 5110 project artwork with twelve individually fitted dial caps. The pale keymat transmits light around the opaque Liberation Sans Bold lettering. [Handset reference](https://www.mobilephonemuseum.com/phone-detail/nokia-5110)

Original Nokia 5130 project artwork using the shared 5110 mould, aligned dial caps and model-specific print. The pale keymat transmits light around Liberation Sans Bold Italic lettering and drawn symbols. Key markings were cross-checked against [Santeri Viinamäki’s labelled 5130 photograph](https://commons.wikimedia.org/wiki/File:Nokia_5130_(1998).jpg). [Handset reference](https://www.ebay.co.uk/p/2175648200)

Original Nokia 5190 project artwork using the shared 5110 mould. The pale keymat transmits light around the opaque Liberation Sans Bold lettering. [Handset reference](https://www.mercari.com/us/item/m29534475910/)

Original Nokia 5110i project artwork with twelve individually fitted dial caps. The pale keymat transmits light around the opaque Liberation Sans italic and bold italic outlines. The brushed LCD surround, spiral power recess, Navi inlay and scalloped key seats follow two photographed handsets. [Second handset](https://www.gqindia.com/galleries/An-ode-to-Nokia-) · [Handset reference](https://ithistory.org/hardware/nokia-5110i)

The original metallic blue-green 6110 shell and keypad are project vector artwork. The keypad uses Liberation Sans Bold outlines. [Museum reference](https://www.mobilephonemuseum.com/phone-detail/nokia-6110)

The satin silver 6190 derives its mould and 21 controls from the 6110 artwork. The Omnipoint badge and TALK and END legends follow the regional handset. The keypad uses Liberation Sans Bold outlines. [Museum reference](https://www.mobilephonemuseum.com/phone-detail/6190)

Original project vector paths for the graphite and silver handset, dial key profiles and printed legends. [Mobile Phone Museum](https://www.mobilephonemuseum.com/phone-detail/nokia-3210) · [Nokia 3210 user guide](https://www.instructionsmanuals.com/sites/default/files/2019-05/Nokia-3210-en.pdf#page=11)

Project vector artwork for the graphite blue and silver Nokia 6210, including individually registered printed key legends and lettering outlined from Liberation Sans and Liberation Sans Narrow. [Mobile Phone Museum](https://www.mobilephonemuseum.com/phone-detail/nokia-6210) · [Nokia 6210 original guide, pp. 17–18](https://altehandys.de/downloads/man-no-6210.pdf#page=17)

Original Nokia 6250 handset artwork, shoulder bumpers and key markings. [Frontal specimen](https://vintagemobile.fr/products/nokia-6250) · [Independent museum specimen](https://www.nokiamuseum.net/nokia-6250---2000) · [Nokia 6250 guide, p. 23](https://www.mobilgyujtemeny.hu/letolt/User%20manual/Nokia/nokia_6250_usermanual_en.pdf#page=23)

Original deep blue Nokia 2100 body, silver trim and keypad vectors. Santeri Viinamäki’s photograph informed the cap outlines and registered historic markings. The photo stays in the local study. The SVG and its rendered textures are available under [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/). [Photograph and attribution](https://commons.wikimedia.org/wiki/File:Nokia_2100_(2003).jpg) · [Nokia’s announcement, white backlight and display](https://www.globenewswire.com/news-release/2002/11/04/1845069/0/en/Nokia-introduces-a-new-affordable-handset-for-first-time-users.html)

The pearl-white handset and its circular foil pattern use original paths. Key lettering uses Liberation Sans outlines alongside hand-drawn symbols. Clear keymat outlines, rocker ridges and control markings follow the [NokiaVerse handset](https://www.nokiaverse.com/phone/nokia-3610). The Latin-only print layout is visible in the [product photograph](https://fdn2.gsmarena.com/vv/pics/nokia/no3610_00.jpg). The pearl casing is registered against the [Nokia Museum’s NAM-1](https://www.nokiamuseum.net/nokia-3610---2002). [Nokia’s original launch, Xpress-on finishes and lighting](https://www.globenewswire.com/news-release/2002/06/27/1845677/0/en/The-Cool-Nokia-3610-Exudes-Fun-in-a-Fresh-Way.html)
