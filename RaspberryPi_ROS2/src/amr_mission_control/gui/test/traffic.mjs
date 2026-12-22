/** Fleet traffic rules (lib/traffic.js): the same ticks as fleet_server.py, and the Preview fleet driving. */
import test, { mock } from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";

const traces = JSON.parse(readFileSync(new URL("./traffic_traces.json", import.meta.url), "utf8"));

/** Deterministic Math.random. */
function seeded(seed) {
  let a = seed + 1;
  return () => {
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/** Free space between two robots' footprints, racks included (0: they touch or overlap). */
function footprintGap(r, o) {
  const corners = ({ state: { robot_pose: p, carrying } }) => {
    const [hx, hy] = carrying ? [0.525, 0.525] : [0.35, 0.32], c = Math.cos(p.yaw), s = Math.sin(p.yaw);
    return [[hx, hy], [-hx, hy], [-hx, -hy], [hx, -hy]].map(([a, b]) => [p.x + c * a - s * b, p.y + s * a + c * b]);
  };
  const A = corners(r), B = corners(o);
  let sep = 0;
  for (const P of [A, B]) {
    for (let i = 0; i < 2; i++) {
      const ex = P[i + 1][0] - P[i][0], ey = P[i + 1][1] - P[i][1], n = Math.hypot(ex, ey);
      const on = (Q) => Q.map(([x, y]) => (-ey * x + ex * y) / n), a = on(A), b = on(B);
      sep = Math.max(sep, Math.min(...b) - Math.max(...a), Math.min(...a) - Math.max(...b));
    }
  }
  return sep;
}

export async function previewDrive(load, seed, seconds) {
  const { FleetPreview } = await load("/src/lib/fleetPreview.js");
  const real = { now: Date.now, random: Math.random, fetch: globalThis.fetch };
  let t = 1.7e12;
  Date.now = () => t;
  Math.random = seeded(seed);
  globalThis.fetch = async () => { throw new Error("no map needed: the robots drive on lanes"); };
  try {
    const f = new FleetPreview();
    f.ready.catch(() => {});
    f.robots.push(f.pending);
    Object.assign(f.pending, { adopted: true });
    Object.assign(f.pending.info, { id: "AMR-04", stack: { ...f.robots[0].info.stack } });
    f.pending.maps = f.robots[0].maps;
    f.pending = null;
    let closest = Infinity, stall = 0, moved = t, tasks = 0;
    let last = f.robots.map((r) => ({ ...r.state.robot_pose }));
    const say = f.event.bind(f);
    f.event = (text, ...rest) => { tasks += / is now occupied /.test(text); say(text, ...rest); };
    for (let i = 0; i < seconds * 20; i++) {
      t += 50;
      f.tick(0.05);
      const R = f.robots;
      for (let a = 0; a < R.length; a++) for (let b = a + 1; b < R.length; b++) closest = Math.min(closest, footprintGap(R[a], R[b]));
      const moving = R.some((r, k) => Math.hypot(r.state.robot_pose.x - last[k].x, r.state.robot_pose.y - last[k].y) > 0.05);
      const told = f.conflicts.some((c) => c.kind === "deadlock" || c.kind === "blocked");
      if (moving || told || R.every((r) => !r.exec)) { moved = t; last = R.map((r) => ({ ...r.state.robot_pose })); }
      stall = Math.max(stall, (t - moved) / 1000);
    }
    return { closest, stall, tasks };
  } finally {
    Date.now = real.now;
    Math.random = real.random;
    globalThis.fetch = real.fetch;
  }
}

export function trafficTests(getLoad) {
  for (const [name, trace] of Object.entries(traces)) {
    test(`traffic.js holds the same robots as fleet_server.py: ${name}`, async () => {
      const { trafficTick, createTrafficMemory } = await getLoad()("/src/lib/traffic.js");
      const mem = createTrafficMemory();
      const bots = trace.robots.map(([key, priority]) => ({ key, label: key, priority, map: "m", hold: null, clearSince: null, movingSince: null }));
      for (const [t, row, kinds] of trace.ticks) {
        row.forEach(([x, y, state, step, route, left], i) => {
          const pts = trace.plans[route], speed = trace.robots[i][2];
          Object.assign(bots[i], { pose: { x, y }, mission: { state, step, speed, carrying: false },
            plan: pts.slice(pts.length - left).map((p) => ({ x: p[0], y: p[1] })) });
        });
        const { conflicts } = trafficTick(bots, t, mem, trace.lanes, []);
        assert.deepEqual(bots.map((b) => [b.hold?.by ?? null, b.hold?.reason ?? null]), row.map((r) => r.slice(6)), `at ${t}`);
        assert.deepEqual(conflicts.map((c) => c.kind).sort(), kinds, `at ${t}`);
      }
    });
  }

  test("four Preview robots work a simulated hour without touching or standing still unreported", async () => {
    mock.timers.reset();
    const r = await previewDrive(getLoad(), 1, 3600);
    assert.ok(r.closest > 0, `closest footprints ${r.closest}`);
    assert.ok(r.stall < 60, `stood still for ${r.stall} s`);
    assert.ok(r.tasks > 20, `${r.tasks} racks moved`);
  });
}
