/* Local contact peer for one SIR link. This is the other end of the
 * wire. It has no access to the handset, its firmware or its memory. */
(function (root, factory) {
  if (typeof module === "object" && module.exports) module.exports = factory();
  else root.DCT3Irda = factory();
}(typeof self !== "undefined" ? self : this, function () {
  "use strict";

  const BOF = 0xc0, EOF = 0xc1, ESC = 0x7d;
  const MAX_CARD = 4096, MAX_PACKET = MAX_CARD + 512;
  const rates = [9600, 19200, 38400, 57600, 115200];
  const ascii = s => Array.from(s, c => c.charCodeAt(0));
  const word = n => [n >> 8, n & 255];
  const size = (p, i) => p[i] * 256 + p[i + 1];
  const matches = (p, i, bytes) => bytes.every((b, j) => p[i + j] === b);

  function fcs(bytes) {
    let state = 0xffff;
    for (const b of bytes) {
      state ^= b;
      for (let i = 0; i < 8; i++) state = (state >>> 1) ^ (state & 1 ? 0x8408 : 0);
    }
    return state ^ 0xffff;
  }

  function encode(bytes, extra = 11) {
    const crc = fcs(bytes);
    const wire = Array(extra).fill(0xff);
    wire.push(BOF);
    for (const b of [...bytes, crc & 255, crc >> 8]) {
      if (b === BOF || b === EOF || b === ESC) wire.push(ESC, b ^ 0x20);
      else wire.push(b);
    }
    wire.push(EOF);
    return Uint8Array.from(wire);
  }

  class Decoder {
    constructor() {
      this.buffer = new Uint8Array(2052);
      this.length = -1;
      this.rejected = 0;
    }

    feed(bytes, deliver) {
      for (const b of bytes) {
        if (b === BOF) {
          this.length = 0;
          this.escaped = false;
        } else if (this.length < 0) {
          continue;
        } else if (b === EOF) {
          const n = this.length;
          this.length = -1;
          if (this.escaped || n < 4 || fcs(this.buffer.subarray(0, n)) !== 0x0f47)
            this.rejected++;
          else deliver(this.buffer.slice(0, n - 2));
        } else if (this.length >= this.buffer.length) {
          this.length = -1;
          this.rejected++;
        } else if (!this.escaped && b === ESC) {
          this.escaped = true;
        } else {
          this.buffer[this.length++] = this.escaped ? b ^ 0x20 : b;
          this.escaped = false;
        }
      }
    }
  }

  function contact(bytes) {
    if (!(bytes instanceof Uint8Array) || !bytes.length || bytes.length > MAX_CARD || bytes.includes(0))
      throw Error("Choose a vCard up to 4 KiB");
    // Preserve the caller's encoded name and number, including eight-bit
    // text. OBEX uses the size after converting line endings to CRLF.
    const text = String.fromCharCode(...bytes).replace(/\r\n?|\n/g, "\r\n").replace(/(\r\n)+$/, "");
    if (!/^BEGIN:VCARD\r\n/i.test(text) || !/\r\nEND:VCARD$/i.test(text) ||
        /\r\nBEGIN:VCARD/i.test(text) || text.length + 2 > MAX_CARD)
      throw Error("Choose a file containing one vCard");
    return Uint8Array.from(ascii(text + "\r\n"));
  }

  // Connectionless OBEX over the LSAP 70 UI service. The first fragment
  // carries the total length. Do not deliver a partial or reordered card.
  class Inbox {
    accept(frame, now) {
      if (!matches(frame, 0, [0xff, 0x13, 0x70, 0x70, 1]) || frame.length < 7) return;
      const id = frame[5];
      if (this.data && now - this.last > 5000) this.data = null;
      this.last = now;
      if ((id & 15) === 0) {
        this.data = [];
        this.next = id;
      }
      if (id !== this.next || !this.data) {
        this.data = null;
        return;
      }
      this.next++;
      this.data.push(...frame.subarray(6));
      const data = this.data, total = size(data, 1);
      if (data.length >= 3 && total <= MAX_PACKET && data.length < total) return;
      this.data = null;
      if (data[0] !== 0x82 || data.length !== total || total > MAX_PACKET) return;
      const body = [];
      for (let i = 3; i < total;) {
        const kind = data[i] >> 6;
        const length = kind === 3 ? 5 : kind === 2 ? 2 : size(data, i + 1);
        if (!length || (kind < 2 && length < 3) || i + length > total) return;
        if (data[i] === 0x48 || data[i] === 0x49) body.push(...data.slice(i + 3, i + length));
        if (data[i] === 0x49) {
          if (i + length !== total) return;
          // The name in the OBEX header never selects a local file.
          const bytes = Uint8Array.from(body);
          try { contact(bytes); } catch { return; }
          return bytes;
        }
        i += length;
      }
    }
  }

  function header(id, data) {
    return [id, ...word(3 + data.length), ...data];
  }

  // Split at the negotiated OBEX packet size. Each PUT has a separate
  // IrLAP acknowledgement and non-final bodies require Continue.
  function put(card, offset, max) {
    const fields = offset ? [] : [
      ...header(1, [...ascii("contact.vcf"), 0].flatMap(b => [0, b])),
      ...header(0x42, ascii("text/x-vcard\0")),
      0xc3, 0, 0, ...word(card.length)
    ];
    const room = max - 6 - fields.length;
    if (room <= 0) throw Error("The OBEX packet limit is too small for a vCard");
    const end = Math.min(offset + room, card.length);
    const final = end === card.length;
    const body = header(final ? 0x49 : 0x48, card.subarray(offset, end));
    return { end, data: header(final ? 0x82 : 0x02, [...fields, ...body]) };
  }

  const LINK = 0x46, LOCAL = 0x4a, IAS = 0;
  const broadcast = [255, 255, 255, 255];

  const PN_CLIENT = 4;
  const PN_PREFIX = [0, 0x14, 0x7f, 0, 0x12];
  const PN_CONTACT = [12, 12, 4, 4, 2, 0xe2, 0];

  function parameter(packet, pos, id) {
    for (; pos + 2 < packet.length; pos += 2 + packet[pos + 1])
      if (packet[pos] === id && packet[pos + 1] === 1) return packet[pos + 2];
    return 0;
  }

  function negotiatedRate(ua, mask) {
    const common = parameter(ua, 10, 1) & mask;
    for (let i = rates.length - 1; i >= 0; i--)
      if (common & (2 << i)) return rates[i];
    throw Error("No common SIR data rate");
  }

  function query(client, name, key) {
    return [IAS, client, 0x84, name.length, ...ascii(name), key.length, ...ascii(key)];
  }

  // The older phone sends a single PhoNet message. Its compact vCard
  // omits VERSION. Keep every field and never truncate a name or number.
  function phoneCard(card, frameLimit) {
    const limit = frameLimit - 4 - PN_PREFIX.length - PN_CONTACT.length; // LSAP pair and length
    if (card.length > limit) {
      const text = String.fromCharCode(...card).replace(/^(BEGIN:VCARD\r\n)VERSION:2\.1\r\n/i, "$1");
      card = Uint8Array.from(ascii(text));
    }
    if (card.length > limit) throw Error("PhoNet requires one short contact of at most " + limit + " bytes");
    return card;
  }

  // GetValueByClass returns a list of object-id/value pairs. One
  // object and an integer service selector are sufficient for this peer.
  function selector(info) {
    if (info.length !== 13 || !matches(info, 0, [LOCAL, IAS, 0x84, 0, 0, 1]) ||
        !matches(info, 8, [1, 0, 0, 0]) || !info[12] || info[12] >= 0x70)
      throw Error("No usable service in the IAS response");
    return info[12];
  }

  const PN_SERVER = 6;
  const same = (data, bytes) => data.length === bytes.length && matches(data, 0, bytes);

  // The 61xx initiates a link for its outgoing card. Later phones send
  // connectionless OBEX after discovery, so leave their slots unanswered.
  class PhoneReceiver {
    constructor(local, mask) {
      this.local = local;
      this.mask = mask;
      this.reset();
    }

    reset() {
      this.remote = this.link = this.reply = this.card = this.drain = null;
      this.ias = this.client = this.request = this.last = null;
      this.announced = this.selected = false;
      this.expires = Infinity;
    }

    discover(p, now) {
      if (p.length < 14 || !matches(p, 7, broadcast) || p[11] !== 1 || p[13] !== 0 ||
          matches(p, 3, broadcast) || matches(p, 3, this.local)) return;
      if (p[12] === 255) {
        // A final XID slot carries the service hints. Remember the
        // legacy pair for this device only, then answer its next sweep.
        if (this.remote && !matches(p, 3, this.remote)) this.announced = false;
        this.remote = matches(p, 14, [0x81, 1, 0]) ? p.slice(3, 7) : null;
        if (!this.remote) this.announced = false;
        this.expires = now + 2500;
      } else if (p.length === 14 && p[12] < 6 && this.remote && matches(p, 3, this.remote)) {
        // Flags 01 select six slots. A slow handset can take longer than
        // the discovery timeout to finish a sweep while still polling us.
        // Answer only slot zero and expire after silence from this sender.
        if (p[12] === 0) {
          this.announced = true;
          this.reply = [0xfe, 0xbf, 1, ...this.local, ...this.remote, 1, 0, 0,
                        0xb1, 0x25, 0, ...ascii("DCT-3 peer")];
        }
        if (this.announced) this.expires = now + 2500;
      }
    }

    connect(p, now) {
      if (!this.announced || !matches(p, 2, this.remote) || !matches(p, 6, this.local) ||
          !p[10] || (p[10] & 1) || p[10] === 0xfe) return;
      const common = parameter(p, 11, 1) & this.mask;
      if (!common || !(parameter(p, 11, 0x83) & 1)) return;
      this.link = p[10];
      this.rx = this.tx = 0;
      this.expires = now + 2500;
      this.reply = [this.link, 0x73, ...this.local, ...this.remote, 1, 1, common,
        0x82, 1, 4, 0x83, 1, 1, 0x84, 1, 1, 0x85, 1, 0xfc, 0x86, 1, 1, 8, 1, 15];
    }

    service(data) {
      const src = data[1];
      if (!src || src >= 0x70 || this.card) return;
      if (!this.ias && same(data, [0x80, src, 1, 0])) {
        this.ias = src;
        return [src | 0x80, IAS, 0x81, 0];
      }
      if (src === this.ias && matches(data, 0, [IAS, src, 0x84])) {
        if (!same(data, query(src, "Nokia:PhoNet", "IrDA:IrLMP:LsapSel")))
          return [src, IAS, 0x84, 1];
        this.selected = true;
        return [src, IAS, 0x84, 0, 0, 1, 0, PN_SERVER, 1, 0, 0, 0, PN_SERVER];
      }
      if (this.selected && !this.client && same(data, [PN_SERVER | 0x80, src, 1, 0])) {
        this.client = src;
        return [src | 0x80, PN_SERVER, 0x81, 0];
      }
      if (src !== this.client || !matches(data, 0, [PN_SERVER, src, ...PN_PREFIX]) ||
          size(data, 7) !== data.length - 9 || !matches(data, 9, PN_CONTACT)) return;
      const bytes = data.slice(9 + PN_CONTACT.length);
      try { contact(bytes); } catch { return; }
      this.card = bytes;
    }

    accept(p, now) {
      if (this.reply || this.drain) return;
      if (!this.link) {
        if (matches(p, 0, [0xff, 0x3f, 1])) this.discover(p, now);
        if (matches(p, 0, [0xff, 0x93])) this.connect(p, now);
        return;
      }
      if (p[0] !== (this.link | 1)) return;
      const control = p[1];
      if (control === 0x53 && p.length === 2) {
        this.reply = [this.link, 0x73, ...this.local, ...this.remote];
        // At 9600 bit/s even a fully escaped UA (37 octets) takes
        // under 39 ms. Allow one more DSP frame before closing the port.
        this.drain = now + 45;
        return;
      }
      if (!(control & 0x10)) return;
      if (this.request && same(p, this.request)) {
        this.reply = this.last;
        return;
      }
      if ((control >> 5) !== this.tx) return;
      if ((control & 31) === 0x11 && p.length === 2) {
        this.reply = [this.link, (this.rx << 5) | 0x11];
        return;
      }
      if ((control & 1) || ((control >> 1) & 7) !== this.rx || p.length > 66) return;
      this.expires = now + 2500;
      this.rx = (this.rx + 1) & 7;
      const result = this.service(p.subarray(2));
      if (result) {
        this.reply = [this.link, (this.rx << 5) | 0x10 | (this.tx << 1), ...result];
        this.tx = (this.tx + 1) & 7;
      } else this.reply = [this.link, (this.rx << 5) | 0x11];
      this.request = p;
      this.last = this.reply;
    }
  }

  class Peer {
    constructor({ notify = () => {}, rate = 115200, attempts = 3,
                  address = [0x45, 0x23, 0x1b, 0x2a] } = {}) {
      if (!rates.includes(rate)) throw Error("Unsupported SIR rate");
      if (address.length !== 4 || address.some(b => !Number.isInteger(b) || b < 0 || b > 255) ||
          matches(address, 0, broadcast)) throw Error("Invalid IrDA device address");
      if (!Number.isInteger(attempts) || attempts < 1) throw Error("Invalid discovery attempt count");
      this.maxAttempts = attempts;
      this.local = Array.from(address);
      this.mask = (4 << rates.indexOf(rate)) - 2;
      this.notify = notify;
      this.listener = new PhoneReceiver(this.local, this.mask);
      this.decoder = new Decoder();
      this.inbox = new Inbox();
      this.sent = this.received = 0;
      this.phase = "idle";
    }

    send(bytes) {
      if (this.phase !== "idle" || this.listener.link) throw Error("A card transfer is already in progress");
      this.card = contact(bytes);
      this.listener.reset();
      this.phase = "wait";
      this.offset = this.tx = this.rx = this.attempts = 0;
      this.rate = 9600;
      this.pending = null;
      this.timeout = Infinity;
    }

    schedule(phase, packet, delay = 16) {
      this.phase = phase;
      this.pending = packet;
      this.due = this.now + delay;
      this.timeout = Infinity;
    }

    discover() {
      this.attempts++;
      this.schedule("discover", [0xff, 0x3f, 1, ...this.local, ...broadcast, 0, 0, 0], 500);
    }

    rr() {
      return [LINK | 1, (this.rx << 5) | 0x11];
    }

    // Window one. The remote sequence number acknowledges one information
    // packet. A supervisory poll does not advance either counter.
    info(phase, data) {
      const control = (this.rx << 5) | 0x10 | (this.tx << 1);
      this.tx = (this.tx + 1) & 7;
      this.polls = 0;
      this.schedule(phase, [LINK | 1, control, ...data]);
    }

    obex(phase, data) {
      this.info(phase, [this.service, LOCAL, 1, ...data]);
    }

    sendPart() {
      const part = put(this.card, this.offset, this.limit);
      this.offset = part.end;
      this.obex("put", part.data);
    }

    response(data) {
      switch (this.phase) {
      case "ias-connect": {
        if (!matches(data, 0, [LOCAL | 0x80, IAS, 0x81, 0])) throw Error("IAS connection refused");
        this.info("ias-query", query(LOCAL, "OBEX", "IrDA:TinyTP:LsapSel"));
        return;
      }
      case "ias-query":
        if (data.length === 4 && matches(data, 0, [LOCAL, IAS, 0x84, 1])) {
          // Class unavailable. Ask IAS for IrLMP, without TinyTP.
          this.info("phonet-query", query(LOCAL, "Nokia:PhoNet", "IrDA:IrLMP:LsapSel"));
          return;
        }
        this.service = selector(data);
        this.notify({ type: "service", selector: this.service });
        this.info("ias-close", [0x80, LOCAL, 2, 1]);
        return;
      case "phonet-query":
        this.service = selector(data);
        this.card = phoneCard(this.card, this.frameLimit);
        this.notify({ type: "service", name: "PhoNet", selector: this.service });
        this.info("phonet-connect", [this.service | 0x80, PN_CLIENT, 1, 0]);
        return;
      case "phonet-connect":
        if (!matches(data, 0, [PN_CLIENT | 0x80, this.service, 0x81, 0]))
          throw Error("PhoNet connection refused");
        this.info("phonet-send", [this.service, PN_CLIENT, ...PN_PREFIX,
          ...word(this.card.length + PN_CONTACT.length), ...PN_CONTACT, ...this.card]);
        return;
      case "ttp-connect":
        if (!matches(data, 0, [LOCAL | 0x80, this.service, 0x81, 0]) || !data[4])
          throw Error("TinyTP connection refused");
        this.obex("obex-connect", [0x80, 0, 7, 0x10, 0, 1, 0]);
        return;
      }
      if (!matches(data, 0, [LOCAL, this.service]) || data.length < 6 ||
          size(data, 4) !== data.length - 3 || (data[2] & 0x80))
        throw Error("Invalid OBEX response");
      const more = this.phase === "put" && this.offset < this.card.length;
      if (data[3] !== (more ? 0x90 : 0xa0))
        throw Error("OBEX " + this.phase + " returned 0x" + data[3].toString(16));
      if (this.phase === "obex-connect") {
        if (data.length < 10) throw Error("Missing OBEX packet limit");
        this.limit = Math.min(size(data, 8), 123);
        this.sendPart();
      } else if (more) {
        this.sendPart();
      } else if (this.phase === "put") {
        this.notify({ type: "accepted", bytes: this.offset });
        this.obex("obex-close", [0x81, 0, 3]);
      } else if (this.phase === "obex-close") {
        this.info("ttp-close", [this.service | 0x80, LOCAL, 2, 1]);
      }
    }

    frame(p) {
      this.received++;
      if (this.phase === "idle") this.listener.accept(p, this.now);
      if (this.listener.link) return;
      const card = this.inbox.accept(p, this.now);
      if (card) this.notify({ type: "card", bytes: card });
      if (this.pending || this.phase === "idle" || this.phase === "wait") return;
      if (this.phase === "discover") {
        if (p.length < 14 || !matches(p, 0, [0xfe, 0xbf, 1]) ||
            !matches(p, 7, this.local)) return;
        this.remote = p.slice(3, 7);
        let pos = 14;
        while (pos < p.length && (p[pos++] & 0x80)) {}
        const name = String.fromCharCode(...p.subarray(pos + 1)).replace(/[^ -~]/g, "").slice(0, 64);
        this.notify({ type: "discovered", name });
        this.schedule("end-slots", [0xff, 0x3f, 1, ...this.local, ...broadcast,
          0, 255, 0, 0x84, 4, 0, ...ascii("DCT-3 peer")], 138);
        return;
      }
      if (p[0] !== LINK) return;
      const control = p[1];
      if (this.phase === "negotiate" || this.phase === "disconnect") {
        if (control !== 0x73 || !matches(p, 2, this.remote) || !matches(p, 6, this.local)) return;
        if (this.phase === "disconnect") {
          this.phase = "idle";
          this.timeout = Infinity;
          this.card = null;
          this.notify({ type: "complete" });
        } else {
          this.rate = negotiatedRate(p, this.mask);
          // The tested IrLMP endpoints offer either 64 or 128 bytes.
          this.frameLimit = parameter(p, 10, 0x83) & 2 ? 128 : 64;
          this.notify({ type: "connected", rate: this.rate });
          this.schedule("ready", this.rr());
        }
        return;
      }
      if (this.phase === "ttp-close" && (control === 0x53 || (control & 15) === 1)) {
        this.schedule("disconnect", [LINK | 1, 0x53]);
        return;
      }
      if ((control >> 5) !== this.tx) return;
      if ((control & 15) === 1) {
        if (this.phase === "ready") this.info("ias-connect", [0x80, LOCAL, 1, 0]);
        else if (this.phase === "ias-close")
          this.info("ttp-connect", [this.service | 0x80, LOCAL, 1, 0, 12]);
        else if (this.phase === "phonet-send") {
          // RR acknowledges a frame. The user still decides whether to save it.
          this.notify({ type: "acknowledged", bytes: this.card.length });
          this.schedule("disconnect", [LINK | 1, 0x53]);
        } else if (++this.polls <= 8) this.schedule(this.phase, this.rr(), 40);
        return;
      }
      if ((control & 1) || ((control >> 1) & 7) !== this.rx) return;
      this.rx = (this.rx + 1) & 7;
      this.response(p.subarray(2));
    }

    transmit(port, packet) {
      if (!port.write(encode(packet))) throw Error("Infrared receiver unavailable");
      this.sent++;
    }

    // Time belongs to the caller. Web replays use guest milliseconds,
    // while the paced native PTY uses a monotonic host clock.
    pump(port, now) {
      if (now < this.now) {
        this.decoder = new Decoder();
        this.inbox = new Inbox();
        if (this.phase !== "idle" && this.phase !== "wait") throw Error("Handset restarted during transfer");
      }
      const listener = this.listener;
      if (now < this.now || (!listener.drain && now >= listener.expires)) listener.reset();
      this.now = now;
      this.decoder.feed(port.read(), packet => this.frame(packet));
      if (listener.drain && now >= listener.drain) {
        const bytes = listener.card;
        listener.reset();
        if (bytes) this.notify({ type: "card", bytes });
      }
      // Only a directly attached module exposes the power state. On a
      // PTY the peer learns that reception is active from the first XID.
      if (port.baud === 0) {
        if (!listener.drain || listener.reply) listener.reset();
        this.inbox.data = null;
        this.decoder.length = -1;
        if (this.phase !== "idle" && this.phase !== "wait") throw Error("Infrared switched off during transfer");
        return;
      }
      if (this.phase === "wait") this.discover();
      if (this.phase === "idle") {
        if (listener.reply) {
          this.transmit(port, listener.reply);
          listener.reply = null;
        }
        return;
      }
      if (now >= this.timeout) {
        if (this.phase === "discover" && this.attempts < this.maxAttempts) this.discover();
        else throw Error("Infrared timeout during " + this.phase);
      }
      if (now < this.due) return;
      if (this.pending) {
        this.transmit(port, this.pending);
        this.pending = null;
        this.timeout = now + 1500;
      } else if (this.phase === "ready") {
        // The first poll can cross the handset's baud change. RR carries
        // no payload or new sequence number. Keep the original timeout.
        this.transmit(port, this.rr());
      } else return;
      if (this.phase === "ready") this.due = now + 500;
      if (this.phase === "end-slots") {
        // SNRM negotiates rate, turnaround, data and window sizes, BOFs,
        // minimum turnaround and disconnect threshold. There is no ACK
        // for the final discovery slot.
        this.schedule("negotiate", [0xff, 0x93, ...this.local, ...this.remote, LINK,
          1, 1, this.mask, 0x82, 1, 1, 0x83, 1, 7, 0x84, 1, 1,
          0x85, 1, 1, 0x86, 1, 1, 8, 1, 1], 155);
      }
    }
  }

  return { Peer, Decoder, encode, contact, MAX_CARD };
}));
