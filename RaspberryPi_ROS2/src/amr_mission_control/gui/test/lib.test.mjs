/** Run with `npm test`. Vite loads the sources, so no extra packages are needed. */
import test, { after, before, mock } from "node:test";
import assert from "node:assert/strict";
import { fileURLToPath } from "node:url";
import { createServer } from "vite";
import { trafficTests } from "./traffic.mjs";

const root = fileURLToPath(new URL("..", import.meta.url));
const shim = fileURLToPath(new URL("./react-shim.mjs", import.meta.url));
const near = (a, b, eps = 1e-6) => assert.ok(Math.abs(a - b) < eps, `${a} is not ${b}`);
const settle = async () => { for (let i = 0; i < 20; i++) await new Promise((r) => setImmediate(r)); };

let clock = 1000;
let vite, load;

class FakeSocket {
  static CONNECTING = 0;
  static OPEN = 1;
  static CLOSING = 2;
  static CLOSED = 3;
  static all = [];
  constructor(url) { this.url = url; this.readyState = 0; this.sent = []; FakeSocket.all.push(this); }
  send(text) { if (this.readyState === 1) this.sent.push(JSON.parse(text)); }
  close() { this.readyState = 2; }
  open() { this.readyState = 1; this.onopen({}); }
  publish(topic, msg) { this.onmessage({ data: JSON.stringify({ op: "publish", topic, msg }) }); }
  state(s) { this.publish("/mission_control/state", { data: JSON.stringify(s) }); }
}

before(async () => {
  globalThis.window = { location: { hostname: "robot", search: "" } };
  globalThis.WebSocket = FakeSocket;
  globalThis.requestAnimationFrame = (fn) => setImmediate(fn);
  performance.now = () => clock;
  vite = await createServer({
    root, configFile: false, appType: "custom", logLevel: "error",
    server: { middlewareMode: true, hmr: false, ws: false, watch: null },
    optimizeDeps: { noDiscovery: true, include: [] },
    resolve: { alias: [{ find: /^react$/, replacement: shim }] },
  });
  load = (p) => vite.ssrLoadModule(p);
});
after(() => vite.close());

/* ── grids ──────────────────────────────────────────────────────────── */
const META = { resolution: 0.5, origin: [-1, 2], occupied_thresh: 0.65, free_thresh: 0.196 };
const pgm = (header, px) => Uint8Array.from([...Buffer.from(header), ...px]).buffer;

test("PGM row 0 is the top of the map, and the editor writes the same image back", async () => {
  const { gridFromPGM, gridToPGM, valueAt } = await load("/src/lib/grid.js");
  const g = gridFromPGM(pgm("P5\n# note\n3 2\n255\n", [0, 254, 205, 254, 254, 0]), META);
  assert.equal(valueAt(g, -0.9, 2.9), 100); // top left
  assert.equal(valueAt(g, 0.4, 2.9), -1); // top right, unknown
  assert.equal(valueAt(g, 0.4, 2.1), 100); // bottom right
  assert.equal(valueAt(g, -0.9, 2.1), 0);
  assert.equal(valueAt(g, -1.1, 2.1), -1); // off the map
  assert.deepEqual([...gridFromPGM(gridToPGM(g).buffer, META).data], [...g.data]);
});

test("broken PGM images are refused", async () => {
  const { gridFromPGM } = await load("/src/lib/grid.js");
  assert.throws(() => gridFromPGM(pgm("P5\n3 2\n255\n", [0, 0]), META), /truncated/);
  assert.throws(() => gridFromPGM(pgm("P5\n1 1\n65535\n", [0, 0]), META), /header/);
  assert.throws(() => gridFromPGM(pgm("P5\n3", []), META), /header/);
});

test("scan ranges are read from an unaligned byte view", async () => {
  const { toFloats } = await load("/src/lib/grid.js");
  const raw = new Uint8Array(9);
  raw.set(new Uint8Array(Float32Array.of(1.5, -2).buffer), 1);
  assert.deepEqual([...toFloats(raw.subarray(1))], [1.5, -2]);
});

/* ── frames and scans ───────────────────────────────────────────────── */
test("a scan lands in the map frame through map > odom > base > lidar", async () => {
  const { TFBuffer } = await load("/src/lib/tf.js");
  const { scanToMap } = await load("/src/lib/live.js");
  const tf = new TFBuffer();
  const t = (parent, child, x, y, yaw) => ({
    header: { frame_id: parent }, child_frame_id: child,
    transform: { translation: { x, y, z: 0 }, rotation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) } },
  });
  tf.ingest({ transforms: [t("map", "odom", 1, 2, Math.PI / 2), t("odom", "base", 3, 0, 0), t("/base", "/laser", 0.5, 0, Math.PI)] });
  const scan = { header: { frame_id: "laser" }, angle_min: 0, angle_increment: Math.PI / 2, range_min: 0.1, range_max: 10 };
  const p = scanToMap(scan, tf, [2, NaN, Infinity, 1]);
  assert.equal(p.length, 4); // NaN and inf dropped
  near(p[0], 1); near(p[1], 3.5, 1e-5); // 2 m "ahead" of the rear-facing lidar is 2 m back along +y
  near(p[2], 0, 1e-5); near(p[3], 5.5, 1e-5);
  assert.equal(scanToMap({ ...scan, header: { frame_id: "nowhere" } }, tf, [1]), null);
});

test("hits next to a wall are explained on every side of it", async () => {
  const { makeGrid } = await load("/src/lib/grid.js");
  const { detectDynamic } = await load("/src/lib/live.js");
  const g = makeGrid({ width: 100, height: 100, resolution: 0.05, origin: [0, 0], data: new Int8Array(10000) });
  g.data[50 * 100 + 50] = 100; // cell 2.50 to 2.55
  const hit = (x, y) => detectDynamic(Float32Array.from([x, y, x, y, x, y]), g).length;
  for (const [x, y] of [[2.375, 2.525], [2.675, 2.525], [2.525, 2.375], [2.525, 2.675]]) assert.equal(hit(x, y), 0, `${x}, ${y}`);
  assert.equal(hit(1, 1), 1);
});

/* ── fleet client ───────────────────────────────────────────────────── */
test("a layout that has not loaded is never saved", async () => {
  const { createHttpFleet } = await load("/src/lib/fleetClient.js");
  const calls = [];
  globalThis.fetch = async (url, o) => { calls.push(o); return { ok: true, json: async () => ({ ok: true }) }; };
  await assert.rejects(createHttpFleet().putLayout({ sync: true }), /hasn't loaded/);
  assert.equal(calls.length, 0);
  await createHttpFleet().putLayout({ lanes: [], racks: [], drop_zones: [], sync: true });
  assert.equal(calls.length, 1);
});

/* ── hooks ──────────────────────────────────────────────────────────── */
const mountROS = async () => {
  const { useROS } = await load("/src/hooks/useROS.js");
  const { createLive } = await load("/src/lib/live.js");
  const { renderHook } = await load(shim);
  const live = createLive();
  FakeSocket.all.length = 0;
  const h = renderHook((p) => useROS(p.on, live, [], "ws://robot:9090"), { on: true });
  await settle();
  return { h, live, sockets: FakeSocket.all };
};
const IDLE = { state: "IDLE" };

test("a link that goes silent turns offline, reconnects, and waits for real data", async (t) => {
  t.mock.timers.enable({ apis: ["setTimeout", "setInterval"] });
  const { h, live, sockets } = await mountROS();
  sockets[0].open();
  await settle();
  assert.equal(h.result.status, "connected");
  sockets[0].state(IDLE);
  live.mapStatic = {};
  clock += 4000; t.mock.timers.tick(1000); await settle();
  assert.equal(h.result.status, "connected");
  clock += 2000; t.mock.timers.tick(1000); await settle();
  assert.equal(h.result.status, "offline");
  assert.equal(live.mapStatic, null);
  sockets[0].state(IDLE); await settle(); // late, from the dead link
  assert.equal(h.result.status, "offline");
  h.result.sendCommand({ action: "start" });
  assert.ok(!sockets[0].sent.some((m) => m.op === "publish"));
  t.mock.timers.tick(1000); await settle();
  assert.equal(sockets.length, 2);
  sockets[1].open(); await settle();
  assert.equal(h.result.status, "offline"); // rosbridge answers, the mission manager has not yet
  sockets[1].state(IDLE); await settle();
  assert.equal(h.result.status, "connected");
  h.unmount();
});

test("the planned path does not outlive its connection", async (t) => {
  t.mock.timers.enable({ apis: ["setTimeout", "setInterval"] });
  const { h, sockets } = await mountROS();
  sockets[0].open(); await settle();
  sockets[0].publish("/plan", { poses: [{ pose: { position: { x: 1, y: 2 } } }] });
  await settle();
  assert.equal(h.result.plan.length, 1);
  sockets[0].onclose({}); await settle();
  t.mock.timers.tick(1000); await settle(); // reconnects before the 1.5 s plan timer
  assert.equal(h.result.plan.length, 0);
  h.unmount();
});

test("a socket that opens after the console closed is closed again", async () => {
  const { useROS } = await load("/src/hooks/useROS.js");
  const { renderHook } = await load(shim);
  FakeSocket.all.length = 0;
  const h = renderHook(() => useROS(true, null, [], "ws://robot:9090"));
  h.unmount(); // roslib has not created the socket yet
  await settle();
  assert.equal(FakeSocket.all.length, 1);
  FakeSocket.all[0].open();
  assert.equal(FakeSocket.all[0].readyState, FakeSocket.CLOSING);
});

test("a late answer from the previous robot is ignored", async () => {
  const { useStack } = await load("/src/hooks/useStack.js");
  const { renderHook } = await load(shim);
  let answer;
  const maps = async () => ({ maps: [{ name: "B" }], default: null, in_use: null });
  const a = { status: () => new Promise((r) => { answer = r; }), maps };
  const b = { status: async () => ({ running: false, who: "b" }), maps };
  const h = renderHook((c) => useStack(c), a);
  h.rerender(b);
  await settle();
  answer({ running: true, who: "a" });
  await settle();
  assert.equal(h.result.status.who, "b");
  h.rerender(null);
  await settle();
  assert.equal(h.result.library.maps.length, 0);
  h.unmount();
});

test("launcher output continues after the launcher restarts", async (t) => {
  t.mock.timers.enable({ apis: ["setTimeout"] });
  const { useStackLogs } = await load("/src/hooks/useStack.js");
  const { renderHook } = await load(shim);
  let log = [1, 2, 3, 4, 5].map((seq) => ({ seq, text: "old" }));
  const client = { logs: async (n) => ({ lines: log.filter((l) => l.seq > n), last: log.at(-1).seq }) };
  const h = renderHook(() => useStackLogs(client, true));
  await settle();
  assert.equal(h.result.length, 5);
  log = [{ seq: 1, text: "new" }];
  t.mock.timers.tick(1000); await settle();
  assert.deepEqual(h.result.map((l) => l.text), ["new"]);
  h.unmount();
});

test("fleet layout: occupancy without a new rev arrives, and a save beats an older read", async (t) => {
  t.mock.timers.enable({ apis: ["setTimeout", "setInterval"] });
  const { useFleet } = await load("/src/hooks/useFleet.js");
  const { renderHook } = await load(shim);
  const layout = { rev: 1, map: null, lanes: [], racks: [{ id: "r1", state: "occupied" }], drop_zones: [] };
  let gate = null;
  globalThis.fetch = async (url) => {
    const json = url.endsWith("/state") ? { robots: [], layout: { rev: 1 } }
      : url.endsWith("/layout") ? structuredClone(layout) : { library: [], robots: {} };
    if (url.endsWith("/layout") && gate) await gate;
    return { ok: true, json: async () => json };
  };
  const h = renderHook(() => useFleet(false));
  await settle();
  assert.equal(h.result.layout.racks[0].state, "occupied");
  layout.racks[0].state = "free";
  t.mock.timers.tick(2000); await settle();
  assert.equal(h.result.layout.racks[0].state, "free");
  let open;
  gate = new Promise((r) => { open = r; });
  t.mock.timers.tick(2000); await settle(); // this read is still under way when the save returns
  h.result.setLayout({ ...layout, rev: 2 });
  open(); await settle();
  assert.equal(h.result.layout.rev, 2);
  h.unmount();
});

/* ── Preview ────────────────────────────────────────────────────────── */
test("Preview never writes into the live store once closed, and Stop wins over a boot", async () => {
  const { PreviewEngine } = await load("/src/lib/previewEngine.js");
  const { createLive } = await load("/src/lib/live.js");
  const { makeGrid } = await load("/src/lib/grid.js");
  const pixels = { data: new Uint8ClampedArray(20 * 20 * 4).fill(254) };
  globalThis.document = { createElement: () => ({ getContext: () => ({ drawImage() {}, getImageData: () => pixels }) }) };
  globalThis.Image = class { naturalWidth = 20; naturalHeight = 20; set src(_) { queueMicrotask(() => this.onload()); } };
  mock.timers.enable({ apis: ["setTimeout"] });
  try {
    const live = createLive();
    const e = new PreviewEngine(live);
    await settle(); // map loaded, boot waiting on its timers
    e.dispose();
    for (let i = 0; i < 4; i++) { mock.timers.tick(1000); await settle(); }
    assert.equal(live.map, null);
    assert.equal(live.mapStatic, null);

    const f = new PreviewEngine(live);
    await settle();
    f.haltStack();
    for (let i = 0; i < 4; i++) { mock.timers.tick(1000); await settle(); }
    assert.equal(f.stack.state, "stopped");
    f.bootStack({ target: "sim", mode: "navigation", map: "Hang1" });
    for (let i = 0; i < 4; i++) { mock.timers.tick(1000); await settle(); }
    assert.equal(f.stack.state, "running");
    assert.ok(live.mapStatic.width === makeGrid(live.mapStatic).width);
    f.send({ action: "estop" });
    f.send({ action: "stop" });
    assert.equal(f.state.state, "ERROR"); // Stop keeps a latched e-stop
    f.dispose();
  } finally { mock.timers.reset(); }
});

trafficTests(() => load);

test("before the first state the robot reads as No data, not Idle", async () => {
  const { WAITING_STATE, missionMeta, normalizeState } = await import("../src/lib/mission.js");
  assert.equal(missionMeta(WAITING_STATE).label, "No data");
  assert.equal(missionMeta(normalizeState({ state: "IDLE" })).label, "Idle");
});

test("a silent e-stop controller and a relay fault show as faults", async () => {
  const { missionMeta, normalizeState } = await import("../src/lib/mission.js");
  const meta = (safety) => missionMeta(normalizeState({ state: "IDLE", safety }));
  assert.equal(meta({ online: false }).tone, "fault");
  assert.equal(meta({ online: true, relay_fault: true }).tone, "fault");
  assert.equal(meta({ online: true, relay_fault: false }).tone, "idle");
  assert.equal(meta(null).tone, "idle");   // simulation: no controller
});
