// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The map's height grids loaded into a radio from a browser (docs/spec/navigate.md 9.5): what tools/topo_write.py
// does, over the same fast codeplug protocol (docs/spec/cps-fast.md) and through the site's own client of it
// (codeplug/fastlink.js). No DOM here: page.js is the page, and the Node test drives this against cpsSimTopo.
//
// The file goes at 0x90000 of the open-firmware flash image and may reach the image's end. One direct session writes
// the blocks whose CRC-32 on the radio isn't the file's: the header's block first with its header erased, the others,
// the header's block last as it is. A session cut short leaves no file, never part of one, and the next write goes on
// from the blocks already there.

import { FastLink, FastError, BLOCK, REASON } from "../../site/static/js/codeplug/fastlink.js";
import { Link, probe, whyNoAnswer } from "../../site/static/js/flasher/link.js";
import { crc32 } from "../../site/static/js/flasher/bytes.js";
import { readHeader, extent, AREA1, AREA1_SIZE } from "../../site/static/js/codeplug/iddb.js";

export { BLOCK, FastError };
export const MAGIC = "TNTP";
export const VERSION = 1;
export const HEADER = 64;
export const IMAGE_AT = 0x90000;		// the file's place in the flash image (TOPO_IMAGE_AT, core/navigate/topo.h)
export const MARK = "TNTP still here.";	// between two of the file's blocks, where the header says (TOPO_MARK)

// A failure the page words: code, and what it needs to say it
export class TopoError extends Error {
	constructor(code, params = {}) {
		super(params.message || code);
		this.name = "TopoError";
		this.code = code;
		this.params = params;
	}
}

const u16 = (b, o) => b[o] | (b[o + 1] << 8);
const u32 = (b, o) => (b[o] | (b[o + 1] << 8) | (b[o + 2] << 16) | (b[o + 3] << 24)) >>> 0;
const text = (b, o, n) => String.fromCharCode(...b.subarray(o, o + n));

// The header's fields of a file that is whole, its length and both its sums checked (topo_write.py check_file).
// Throws TopoError: not_topo, version, short, damaged, mark
export function checkFile(data) {
	if (data.length < HEADER || text(data, 0, 4) !== MAGIC) throw new TopoError("not_topo");
	if (data[4] !== VERSION) throw new TopoError("version", { version: data[4] });
	const length = u32(data, 24), total = u32(data, 28), mark = u32(data, 32), head = u32(data, 40);
	if (length !== data.length) throw new TopoError("short", { length, have: data.length });
	// the whole file with its sum counting as 0; then the header and the sheet table with both sums as 0
	const top = data.slice(0, HEADER);
	top.fill(0, 28, 32);
	if (crc32(data.subarray(HEADER), crc32(top)) !== total) throw new TopoError("damaged");
	const sheets = data[20] * data[21];
	top.fill(0, 40, 44);
	if (crc32(data.subarray(HEADER, HEADER + 4 * sheets), crc32(top)) !== head) throw new TopoError("damaged");
	if (mark && (mark + MARK.length > data.length || text(data, mark, MARK.length) !== MARK)) throw new TopoError("mark");
	return { length, mark, cellM: u16(data, 6), stepM: data[5], sheets, blocks: Math.ceil(length / BLOCK) };
}

// The file as the 4 KB blocks it takes from image address start: a Map address -> bytes, the last block filled with
// 0xFF, in address order
export function blocksOf(data, start) {
	if (start % BLOCK) throw new TopoError("place", { start });
	const out = new Map();
	for (let off = 0; off < data.length; off += BLOCK) {
		const b = new Uint8Array(BLOCK).fill(0xFF);
		b.set(data.subarray(off, off + BLOCK));
		out.set(start + off, b);
	}
	return out;
}

// The link's waits woken by the bytes coming in, not by a 2 ms timer: a browser holds the timers of a tab that isn't
// in front to once a second, and after a few minutes hidden to once a minute, which would stretch a 20 minute write
// into hours. The stream's buf becomes a property that wakes the waits whenever it is set (the stream's pump, clear
// and take all set it); a wait's own timer is only its timeout
export function wakeOnData(link) {
	const s = link.s;
	let buf = s.buf;
	const waiting = new Set();
	Object.defineProperty(s, "buf", {
		configurable: true,
		enumerable: true,
		get: () => buf,
		set: (v) => {
			buf = v;
			for (const w of [...waiting]) w();
		},
	});
	link.waitFor = (test, timeout = link.timeout) => new Promise((resolve) => {
		let timer = null;
		const done = (r) => {
			waiting.delete(look);
			clearTimeout(timer);
			resolve(r);
		};
		// a test that throws ends its wait unanswered rather than inside the stream's pump
		const look = () => {
			let r;
			try {
				r = test(buf);
			} catch {
				done(undefined);
				return;
			}
			if (r !== undefined) done(r);
		};
		waiting.add(look);
		timer = setTimeout(() => {
			let r;
			try { r = test(buf); } catch { r = undefined; }
			done(r);
		}, timeout);
		look();
	});
	return link;
}

// A radio on a stream (link.js SerialStream, or the tests' simulated one), for the height grids
export class TopoRadio {
	// timeout: ms an answer may take; a programming cable's reads take long (codeplug/transport.js uses 8 s)
	constructor(stream, { timeout = 8000 } = {}) {
		this.stream = stream;
		this.link = wakeOnData(new Link(stream, { timeout }));
		this.fl = new FastLink(this.link);
		this.radio = null;
		this.sumsOf = new WeakMap();	// each block's CRC-32, worked out once
	}

	// Which radio answers, and where the file goes on it: {board, git, release, features, start, room, writable}.
	// TopoError no_answer, not_rfoundry (another firmware, or another device's port), no_fast, no_room
	async open() {
		const p = await probe(this.link);
		if (!p) {
			const why = await whyNoAnswer(this.link);
			throw new TopoError(why.kind === "silent" || why.kind === "link" ? "no_answer" : "not_rfoundry", why);
		}
		const features = String(p.features || "").split(",");
		const info = features.includes("CPS_FAST") ? await this.fl.info().catch(() => null) : null;
		if (!info || info.block !== BLOCK) throw new TopoError("no_fast", { board: p.board });
		const start = info.flashStart + IMAGE_AT;
		if (info.end <= start) throw new TopoError("no_room", { board: p.board });
		this.radio = { board: p.board || "?", git: p.git || "", release: p.version?.release || "", features,
			start, room: info.end - start, writable: info.writable };
		return this.radio;
	}

	crc(block) {
		let c = this.sumsOf.get(block);
		if (c === undefined) this.sumsOf.set(block, c = crc32(block));
		return c;
	}

	// Addresses of the blocks whose CRC-32 on the radio isn't the block's, in order (none: the radio holds them all)
	async differ(blocks) {
		const addrs = [...blocks.keys()];
		const out = [];
		for (let i = 0; i < addrs.length;) {
			let n = 1;
			while (i + n < addrs.length && addrs[i + n] === addrs[i] + n * BLOCK) n++;
			for (const s of await this.fl.sums(addrs[i], n)) if (s.crc !== this.crc(blocks.get(s.addr))) out.push(s.addr);
			i += n;
		}
		return out;
	}

	// The radio's DMR ID database: {format, count, fits (in the room the height grids leave it)}, or null for none
	async database() {
		const b = new Uint8Array(AREA1 + BLOCK).fill(0xFF);
		b.set(await this.fl.read(AREA1), AREA1);
		const h = readHeader(b);
		if (!h) return null;
		return { format: h.format, count: h.count, fits: extent(b) <= AREA1 + AREA1_SIZE };
	}

	// A write session, ending one a stopped run left open first (it would refuse a new one for 10 s)
	async begin() {
		try {
			await this.fl.begin(false);
		} catch (e) {
			if (!(e instanceof FastError && e.reason === REASON.STATE)) throw e;
			await this.fl.abort();
			await this.fl.begin(false);
		}
	}

	// Write the blocks that differ from the radio's: the header's block first with its header erased, the others, the
	// header's block last as it is. progress(done, total) after each block; signal stops it between two blocks
	// (TopoError stopped). Returns how many blocks were written (0: the radio held the file already)
	async put(blocks, { progress = () => {}, signal } = {}) {
		const start = this.radio.start;
		const changed = await this.differ(blocks);
		if (!changed.length) return 0;
		const head = blocks.get(start), erased = head.slice();
		erased.fill(0xFF, 0, HEADER);
		const rest = changed.filter((a) => a !== start);
		const total = rest.length + 1;
		await this.begin();
		try {
			await this.fl.write(start, erased);
			for (let k = 0; k < rest.length; k++) {
				if (signal?.aborted) throw new TopoError("stopped");
				await this.fl.write(rest[k], blocks.get(rest[k]));
				progress(k + 1, total);
			}
			await this.fl.write(start, head);
			progress(total, total);
			await this.fl.commit();
		} catch (e) {
			await this.fl.abort();
			throw e;
		}
		return total;
	}

	// Take the file off the radio: its header's block blank, so the radio finds none. False when there was none
	async erase() {
		const b = await this.fl.read(this.radio.start);
		if (text(b, 0, 4) !== MAGIC) return false;
		await this.begin();
		try {
			await this.fl.write(this.radio.start, new Uint8Array(BLOCK).fill(0xFF));
			await this.fl.commit();
		} catch (e) {
			await this.fl.abort();
			throw e;
		}
		return true;
	}

	async close() {
		try {
			await this.stream.close?.();
		} catch {
			// gone already
		}
	}
}
