// stream_frame v2, the framing every espp protocol uses on the wire; mirrors
// components/stream_frame/include/stream_frame.hpp (checked against the C++
// codec's vectors by components/dispatcher/web/test/stream_frame_test.js):
//   [magic u16 0x4F54 "OT"][flags u8][module u8][type u8][correlation u16, if flags bit1][len u32][payload][crc32 u32]
// All multi-byte fields are little-endian; the CRC-32 (zlib) covers everything before it.
const MAGIC0 = 0x54, MAGIC1 = 0x4F;      // u16 0x4F54 "OT", little-endian on the wire
const HEADER_SIZE = 9, CRC_SIZE = 4;     // base header, without the optional correlation id
const CORRELATION_SIZE = 2;              // optional u16 correlation id (flags bit1)
const MAX_PAYLOAD = 4096;                // kMaxPayloadSize: larger lengths are rejected / resynced past
const FLAGS_VERSION = 1;                 // protocol version lives in flags bits 4-7
const FLAGS_REQUEST = (FLAGS_VERSION << 4) | 0; // host->device request: 0x10 (reply bit 0)
const FLAGS_REPLY_BIT = 0x01;            // bit0: device->host reply / event (or a host reply)
const FLAG_CORRELATION = 0x02;           // bit1: the u16 correlation id follows `type`

// CRC-32 (zlib); crc32("123456789") === 0xCBF43926. `seed` chains a CRC over
// several pieces, like the C++ crc32(data, crc).
const CRC_TABLE = (() => {
  const table = new Uint32Array(256);
  for (let i = 0; i < 256; i++) {
    let c = i;
    for (let k = 0; k < 8; k++) c = (c & 1) ? ((c >>> 1) ^ 0xEDB88320) : (c >>> 1);
    table[i] = c >>> 0;
  }
  return table;
})();
function crc32(bytes, seed) {
  let c = (~(seed || 0)) >>> 0;
  for (let i = 0; i < bytes.length; i++) c = CRC_TABLE[(c ^ bytes[i]) & 0xFF] ^ (c >>> 8);
  return (~c) >>> 0;
}
if (crc32(new TextEncoder().encode("123456789")) !== 0xCBF43926) {
  throw new Error("CRC-32 self-test failed");
}

// One encoded frame, like the C++ build_frame(): `reply` sets flags bit0,
// `correlation` (a u16, or null / undefined for none) adds the correlation id.
function encodeFrame(module, type, payload, options) {
  payload = payload || new Uint8Array(0);
  const reply = !!(options && options.reply);
  const correlation = options && options.correlation != null ? options.correlation : null;
  if (payload.length > MAX_PAYLOAD) throw new Error("payload exceeds " + MAX_PAYLOAD + " bytes");
  const ext = correlation == null ? 0 : CORRELATION_SIZE;
  const headerSize = HEADER_SIZE + ext;
  const frame = new Uint8Array(headerSize + payload.length + CRC_SIZE);
  const view = new DataView(frame.buffer);
  view.setUint16(0, 0x4F54, true);
  frame[2] = FLAGS_REQUEST | (reply ? FLAGS_REPLY_BIT : 0) | (ext ? FLAG_CORRELATION : 0);
  frame[3] = module;
  frame[4] = type;
  if (ext) view.setUint16(5, correlation & 0xFFFF, true);
  view.setUint32(5 + ext, payload.length, true);
  frame.set(payload, headerSize);
  view.setUint32(headerSize + payload.length, crc32(frame.subarray(0, headerSize + payload.length)), true);
  return frame;
}

// Incremental parser, like the C++ StreamParser: feed() any chunk of received
// bytes and get back the complete, CRC-verified frames it finished, in order:
//   { frames: [{ flags, reply, correlation, module, type, payload }], text }
// On a bad magic, an oversized length or a CRC mismatch it resyncs one byte
// on. `text` is every byte that is provably not part of a frame (on a stream
// that mixes console output with frames, that is the console output).
class StreamParser {
  constructor() { this.buf = new Uint8Array(0); this.lastActivity = 0; }
  reset() { this.buf = new Uint8Array(0); }
  feed(chunk) {
    const merged = new Uint8Array(this.buf.length + chunk.length);
    merged.set(this.buf, 0); merged.set(chunk, this.buf.length);
    const frames = [];
    // skipped (non-frame) regions of `merged`, as [start, end) index pairs,
    // concatenated once per feed() so a noisy console stream doesn't pay a
    // per-byte cost
    const textRanges = [];
    let textLen = 0;
    const skip = (start, end) => {
      if (end <= start) return;
      const last = textRanges[textRanges.length - 1];
      if (last && last[1] === start) last[1] = end; // coalesce adjacent
      else textRanges.push([start, end]);
      textLen += end - start;
    };
    let pos = 0;
    for (;;) {
      // resync: advance to the next (possibly split) magic
      const runStart = pos;
      while (pos < merged.length &&
             !(merged[pos] === MAGIC0 && (pos + 1 >= merged.length || merged[pos + 1] === MAGIC1))) {
        pos++;
      }
      skip(runStart, pos);
      if (merged.length - pos < 3) break; // need magic + flags before the header size is known
      const flags = merged[pos + 2];
      const ext = (flags & FLAG_CORRELATION) ? CORRELATION_SIZE : 0;
      const headerSize = HEADER_SIZE + ext;
      if (merged.length - pos < headerSize) break;
      const view = new DataView(merged.buffer, merged.byteOffset + pos);
      const len = view.getUint32(5 + ext, true);
      if (len > MAX_PAYLOAD) { skip(pos, pos + 1); pos++; continue; } // remote-supplied length cap
      const total = headerSize + len + CRC_SIZE;
      if (merged.length - pos < total) break;
      const expected = view.getUint32(headerSize + len, true);
      const actual = crc32(merged.subarray(pos, pos + headerSize + len));
      if (actual !== expected) { skip(pos, pos + 1); pos++; continue; } // corrupt: resync
      frames.push({ flags,
                    reply: (flags & FLAGS_REPLY_BIT) !== 0,
                    correlation: ext ? view.getUint16(5, true) : null,
                    module: merged[pos + 3],
                    type: merged[pos + 4],
                    payload: merged.slice(pos + headerSize, pos + headerSize + len) });
      pos += total;
    }
    this.buf = merged.slice(pos);
    this.lastActivity = Date.now();
    const text = new Uint8Array(textLen);
    let off = 0;
    for (const [start, end] of textRanges) {
      text.set(merged.subarray(start, end), off);
      off += end - start;
    }
    return { frames, text };
  }
  // Console text that happens to contain the magic bytes ("TO...") is buffered
  // awaiting a frame that never completes; this hands it back as text once it
  // has been idle for maxAgeMs (call it only when no reply is pending).
  flushStale(maxAgeMs) {
    if (this.buf.length === 0 || Date.now() - this.lastActivity < maxAgeMs) return null;
    const text = this.buf;
    this.buf = new Uint8Array(0);
    return text;
  }
}
