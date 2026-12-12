// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The contour map loader's page logic (tools/topo_loader/loader.js) against cpsSimTopo, a simulated radio that draws
// contour lines: the file checked, its place, a write and a write that goes on after a stop, the check after, the
// erase, and the DMR ID database beside it. topoWriteClientTest.py does the same for tools/topo_write.py.
//
//   make -C tests/host cpsSimTopo && node --test tests/host/topoLoaderTest.mjs

import { test, after } from "node:test";
import assert from "node:assert/strict";
import { spawn } from "node:child_process";
import { readFileSync, mkdtempSync, rmSync, existsSync } from "node:fs";
import { join, dirname } from "node:path";
import { tmpdir } from "node:os";
import { fileURLToPath } from "node:url";

import { checkFile, blocksOf, wakeOnData, TopoRadio, TopoError, BLOCK, IMAGE_AT, HEADER } from "../../tools/topo_loader/loader.js";
import { Link } from "../../site/static/js/flasher/link.js";
import { concat } from "../../site/static/js/flasher/bytes.js";
import { CpsSerial } from "../../site/static/js/codeplug/transport.js";
import * as iddb from "../../site/static/js/codeplug/iddb.js";

const HERE = dirname(fileURLToPath(import.meta.url));
const SIM = join(HERE, "cpsSimTopo");
const DATA = new Uint8Array(readFileSync(join(HERE, "..", "data", "topo", "whakapapa.topo")));
const FLASH_START = 0x20000;		// cpsSim's flash image in its flash, and on the wire
const AT = FLASH_START + IMAGE_AT;
const JOURNAL = [0x19000, 0x1B000];	// cpsSim's journal: every direct write goes through it
const RADIOS = [{ id: "sim", codeplug: { base: 0, end: 0xE00000, names: ["sim"] } }];

if (!existsSync(SIM)) throw new Error(`${SIM} missing: make -C tests/host cpsSimTopo`);

// Simulated radios a failed test left running are ended at the end, or node would wait for them for good
const alive = new Set();
after(() => {
	for (const p of alive) p.kill();
});

// cpsSimTopo as a radio on a serial port, as site/tests/codeplug.test.mjs has cpsSim: its stdin and stdout as a stream.
// close() ends it and gives the flash as the radio left it
function simRadio(args) {
	const d = mkdtempSync(join(tmpdir(), "topo-loader-"));
	const dump = join(d, "flash.bin");
	const p = spawn(SIM, [...args, "--dump", dump], { stdio: ["pipe", "pipe", "inherit"] });
	alive.add(p);
	p.on("close", () => alive.delete(p));
	const s = {
		buf: new Uint8Array(0),
		clear() { s.buf = new Uint8Array(0); },
		take(n) {
			const o = s.buf.slice(0, n);
			s.buf = s.buf.slice(n);
			return o;
		},
		async write(data) { p.stdin.write(data); },
		async close() {
			const done = new Promise((r) => p.on("close", r));
			p.stdin.end();
			await done;
			const flash = new Uint8Array(readFileSync(dump));
			rmSync(d, { recursive: true, force: true });
			return flash;
		},
	};
	p.stdout.on("data", (b) => { s.buf = concat(s.buf, new Uint8Array(b)); });
	return s;
}

// A radio left as a flash image: a simulated one started from it
async function again(flash) {
	const d = mkdtempSync(join(tmpdir(), "topo-loader-img-"));
	const f = join(d, "in.bin");
	const { writeFileSync } = await import("node:fs");
	writeFileSync(f, flash);
	const s = simRadio(["--image", f]);
	s.cleanup = () => rmSync(d, { recursive: true, force: true });
	return s;
}

const same = (a, b) => a.length === b.length && a.every((x, i) => x === b[i]);
const outside = (fl, before, from, to) => same(fl.subarray(0, JOURNAL[0]), before.subarray(0, JOURNAL[0])) &&
	same(fl.subarray(JOURNAL[1], from), before.subarray(JOURNAL[1], from)) && same(fl.subarray(to), before.subarray(to));

test("a file is checked as topo_write.py checks it", () => {
	const info = checkFile(DATA);
	assert.equal(info.length, DATA.length);
	assert.equal(info.cellM, 160);
	assert.equal(info.stepM, 1);
	assert.equal(info.sheets, 2);
	assert.equal(info.blocks, Math.ceil(DATA.length / BLOCK));
	const bad = (f, code) => assert.throws(() => checkFile(f), (e) => e instanceof TopoError && e.code === code, code);
	bad(DATA.slice(0, -100), "short");
	bad(concat(new TextEncoder().encode("IdN"), DATA.subarray(3)), "not_topo");
	const v = DATA.slice();
	v[4] = 2;
	bad(v, "version");
	for (const at of [9, 70, 5000, DATA.length - 1]) {	// the header, the sheet table, a tile, the last byte
		const f = DATA.slice();
		f[at] ^= 1;
		bad(f, "damaged");
	}
	bad(new Uint8Array(10), "not_topo");
});

test("its blocks: 4 KB each from its place, the last filled with 0xFF", () => {
	const blocks = blocksOf(DATA, AT);
	assert.equal(blocks.size, Math.ceil(DATA.length / BLOCK));
	assert.deepEqual([...blocks.keys()], [...blocks.keys()].sort((a, b) => a - b));
	const last = blocks.get(AT + (blocks.size - 1) * BLOCK), tail = DATA.length % BLOCK;
	assert.ok(same(last.subarray(0, tail), DATA.subarray(DATA.length - tail)));
	assert.ok(last.subarray(tail).every((x) => x === 0xFF));
	assert.throws(() => blocksOf(DATA, AT + 1), (e) => e.code === "place");
});

test("a wait ends when the bytes come, not at a timer's next turn", async () => {
	const s = { buf: new Uint8Array(0), clear() { s.buf = new Uint8Array(0); } };
	const link = wakeOnData(new Link(s, { timeout: 60000 }));
	const t0 = Date.now();
	const got = link.waitFor((b) => (b.length >= 3 ? b.length : undefined));
	s.buf = new Uint8Array(1);
	setImmediate(() => { s.buf = new Uint8Array(3); });
	assert.equal(await got, 3);
	assert.ok(Date.now() - t0 < 1000, "woken by the bytes");
	assert.equal(await link.waitFor(() => undefined, 30), undefined, "no answer: the timeout");
	assert.equal(await link.waitFor(() => { throw new Error("x"); }, 30), undefined, "a test that throws: no answer");
	s.clear();
	assert.equal(s.buf.length, 0);
});

test("the file written to a radio, checked, written again, and stopped and finished", async () => {
	const s = simRadio(["--populate"]);
	const r = new TopoRadio(s, { timeout: 4000 });
	const info = await r.open();
	assert.equal(info.board, "sim");
	assert.equal(info.start, AT);
	assert.ok(info.room >= DATA.length && info.writable);
	const blocks = blocksOf(DATA, info.start), n = blocks.size;
	assert.equal((await r.differ(blocks)).length, n, "nothing there yet");
	const seen = [];
	assert.equal(await r.put(blocks, { progress: (d, t) => seen.push([d, t]) }), n);
	assert.deepEqual(seen.at(-1), [n, n]);
	assert.deepEqual(await r.differ(blocks), [], "the radio holds it");
	assert.equal(await r.put(blocks), 0, "nothing to write the second time");

	// stopped after three blocks: the header is erased, so the radio holds no file; the next write finishes it
	const blank = new Map([...blocks.keys()].map((a) => [a, new Uint8Array(BLOCK).fill(0xFF)]));
	assert.equal(await r.put(blank), n, "(the file's blocks blanked)");
	const stop = new AbortController();
	await assert.rejects(r.put(blocks, { signal: stop.signal, progress: (d) => d === 3 && stop.abort() }),
		(e) => e instanceof TopoError && e.code === "stopped");
	const head = await r.fl.read(AT);
	assert.ok(head.subarray(0, HEADER).every((x) => x === 0xFF), "stopped: the header still erased");
	assert.ok(same(head.subarray(HEADER), blocks.get(AT).subarray(HEADER)), "... its block's other bytes written");
	// ... from a page closed mid-write, whose session the radio still holds open: ended, and a new one begun
	await r.fl.begin(false);
	assert.equal(await r.put(blocks), n - 3, "the next write: what was left, and the header");
	assert.deepEqual(await r.differ(blocks), []);

	const flash = await s.close();
	assert.ok(same(flash.subarray(AT, AT + DATA.length), DATA), "the file at the flash image + 0x90000");
	const end = AT + n * BLOCK;
	assert.ok(flash.subarray(AT + DATA.length, end).every((x) => x === 0xFF), "its last block filled with 0xFF");

	// a radio started again from that flash: it holds the file, and an erase blanks the header's block alone
	const s2 = await again(flash);
	const r2 = new TopoRadio(s2, { timeout: 4000 });
	await r2.open();
	assert.deepEqual(await r2.differ(blocks), []);
	assert.equal(await r2.erase(), true);
	assert.equal(await r2.erase(), false, "nothing left to erase");
	const flash2 = await s2.close();
	s2.cleanup();
	assert.ok(flash2.subarray(AT, AT + BLOCK).every((x) => x === 0xFF), "the header's block blank");
	assert.ok(same(flash2.subarray(AT + BLOCK, AT + DATA.length), DATA.subarray(BLOCK)), "the rest left as it was");
	assert.ok(outside(flash2, flash, AT, AT + BLOCK), "nothing else changed (but the journal)");
});

test("a database that needs the room the file takes is told before the write, and left as it is", async () => {
	// a database of 20,000 records written as the codeplug editor writes one: it reaches area 2
	const s = simRadio(["--populate"]);
	const tr = new CpsSerial(s);
	await tr.identify(RADIOS);
	const have = await tr.read({ iddb: false });
	const want = have.clone();
	const records = Array.from({ length: 20000 }, (_, i) => ({ id: 5300000 + i * 3, text: `ZL${i} Name ${i}` }));
	iddb.write(want, records, { format: "N", textLen: 16, end: tr.end });
	assert.ok(iddb.extent(want.bytes) > iddb.AREA2, "(the database reaches area 2)");
	const res = await tr.write(want, have, { iddb: true });
	await tr.verify(want, res.plan);

	const r = new TopoRadio(s, { timeout: 4000 });
	await r.open();
	const db = await r.database();
	assert.equal(db.count, 20000);
	assert.equal(db.fits, false, "it needs the room the file takes");
	const before = await r.fl.read(iddb.AREA1);
	await r.put(blocksOf(DATA, AT));
	assert.ok(same(await r.fl.read(iddb.AREA1), before), "the database's header and first records untouched");
	assert.deepEqual(await r.database(), db, "still stored: the radio leaves it off while the file is there");
	await s.close();

	// a radio with no database, and one that fits the first area
	const s3 = simRadio([]);
	const r3 = new TopoRadio(s3, { timeout: 4000 });
	await r3.open();
	assert.equal(await r3.database(), null);
	await s3.close();
});

test("a port where nothing answers is told apart from a radio without the fast protocol", async () => {
	const quiet = { buf: new Uint8Array(0), received: 0, first: new Uint8Array(0), clear() {}, take() {}, async write() {} };
	const r = new TopoRadio(quiet, { timeout: 50 });
	await assert.rejects(r.open(), (e) => e instanceof TopoError && e.code === "no_answer");
	const old = simRadio(["--populate", "--features", "FM,DMR"]);
	const r2 = new TopoRadio(old, { timeout: 4000 });
	await assert.rejects(r2.open(), (e) => e instanceof TopoError && e.code === "no_fast");
	await old.close();
});
