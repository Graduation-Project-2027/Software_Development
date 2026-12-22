/** Long run of the four Preview robots, not part of `npm test`:
 *    node test/preview_soak.mjs [simulated hours, default 10] [first seed, default 0]
 *  One run per hour, each with its own seed. Exits with 1 if robots touched or stood still unreported. */
import { fileURLToPath } from "node:url";
import { createServer } from "vite";
import { previewDrive } from "./traffic.mjs";

const hours = Number(process.argv[2] || 10), first = Number(process.argv[3] || 0);
globalThis.window = { location: { hostname: "robot", search: "" } };
const vite = await createServer({
  root: fileURLToPath(new URL("..", import.meta.url)), configFile: false, appType: "custom", logLevel: "error",
  server: { middlewareMode: true, hmr: false, ws: false, watch: null }, optimizeDeps: { noDiscovery: true, include: [] },
});
let closest = Infinity, stall = 0, tasks = 0, bad = 0;
const began = performance.now();
for (let k = 0; k < hours; k++) {
  const r = await previewDrive((p) => vite.ssrLoadModule(p), first + k, 3600);
  closest = Math.min(closest, r.closest);
  stall = Math.max(stall, r.stall);
  tasks += r.tasks;
  if (r.closest <= 0 || r.stall >= 60) { bad += 1; console.log(`seed ${first + k}: closest ${r.closest.toFixed(2)} m, unreported standstill ${r.stall.toFixed(0)} s`); }
}
await vite.close();
console.log(`Preview: ${hours} simulated hours, 4 robots, ${tasks} racks moved; closest footprints ${closest.toFixed(2)} m, `
  + `longest unreported standstill ${stall.toFixed(0)} s; ${bad} bad run(s); ${((performance.now() - began) / 1000).toFixed(0)} s, seeds ${first}-${first + hours - 1}`);
process.exit(bad ? 1 : 0);
