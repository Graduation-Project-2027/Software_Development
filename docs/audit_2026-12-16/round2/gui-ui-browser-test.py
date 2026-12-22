"""Drives the built GUI in Chromium against a fake rosbridge + fleet manager. usage: drive_test.py DIST"""
import asyncio, json, sys, time, threading, functools, http.server
import websockets
from playwright.async_api import async_playwright
DIST = sys.argv[1]
WEB, WS, FL = 18431, 18432, 18433
class S: pass
st = S(); st.cmds = []; st.clients = set(); st.answer = True; st.fleet_ok = True; st.fcmds = []
BASE = {"state": "IDLE", "error": "", "estop": False, "robot_pose": {"x": 1, "y": 1, "yaw": 0}, "queue": [], "speed": 0.4,
        "current_task": None, "progress": 0, "carrying": False,
        "locations": {"dock": {"x": 0, "y": 0, "yaw": 0, "name": "Dock"},
                      "racks": [{"id": "r1", "name": "R1", "x": 3, "y": 3, "yaw": 0.0123, "state": "occupied"}], "drop_zones": [], "lanes": []}}
st.state = json.loads(json.dumps(BASE))
async def ws(sock):
    st.clients.add(sock)
    async def pump():
        while True:
            await sock.send(json.dumps({"op": "publish", "topic": "/mission_control/state", "msg": {"data": json.dumps(st.state)}}))
            await asyncio.sleep(0.1)
    t = asyncio.create_task(pump())
    try:
        async for raw in sock:
            m = json.loads(raw)
            if m.get("op") == "publish" and m.get("topic") == "/mission_control/command":
                c = json.loads(m["msg"]["data"]); st.cmds.append((time.time(), c))
                if c["action"] == "estop" and st.answer: st.state.update(state="ERROR", error="estop", estop=True)
    except websockets.ConnectionClosed: pass
    finally: t.cancel(); st.clients.discard(sock)
class Q(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *a): pass
ROB = lambda k, linked, run: {"key": k, "id": k, "label": k, "configured": True, "name": "", "host": "h" + k, "hostname": k, "settings": {"id": k, "max_speed": .4, "priority": 0},
    "stack": {"running": run, "mode": "navigation", "map": "M"}, "status": "online", "adopted": True, "linked": linked,
    "mission": {"state": "IDLE", "pose": {"x": 0, "y": 0, "yaw": 0}, "queue": 0, "progress": 0}, "plan": [], "claim": [], "hold": None, "layout_sync": "off", "log": []}
class F(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def h(self, code, obj):
        b = json.dumps(obj).encode(); self.send_response(code)
        for k, v in (("Access-Control-Allow-Origin", "*"), ("Access-Control-Allow-Headers", "*"), ("Access-Control-Allow-Methods", "*"), ("Content-Length", str(len(b)))): self.send_header(k, v)
        self.end_headers(); self.wfile.write(b)
    def do_OPTIONS(self): self.h(200, {})
    def do_GET(self):
        if self.path.endswith("/state") and not st.fleet_ok: return self.h(500, {"error": "x"})
        if self.path.endswith("/state"): return self.h(200, {"robots": [ROB("A", True, True), ROB("B", False, True)], "traffic": {"conflicts": []}, "warnings": [], "events": [], "layout": {"rev": 1}})
        if self.path.endswith("/layout"): return self.h(200, {"rev": 1, "lanes": [], "racks": [], "drop_zones": []})
        if self.path.endswith("/maps"): return self.h(200, {"library": [], "robots": {}})
        self.h(404, {"error": "no"})
    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0); b = json.loads(self.rfile.read(n) or b"{}"); st.fcmds.append(b); self.h(200, {"ok": True, "sent": ["A"]})
def serve(port, handler):
    s = http.server.ThreadingHTTPServer(("127.0.0.1", port), handler); threading.Thread(target=s.serve_forever, daemon=True).start()
res = []
def check(name, ok, extra=""): res.append(ok); print(("PASS " if ok else "FAIL ") + name, extra, flush=True)
def moving(t0=0): return [c for t, c in st.cmds if t >= t0 and c["action"] == "teleop" and (c["lx"] or c["az"])]
async def stopped(name, wait=0.5):
    """nothing but zero for the last stretch, and a zero was the last word"""
    await asyncio.sleep(0.35); t0 = time.time(); await asyncio.sleep(wait)
    tel = [c for _, c in st.cmds if c["action"] == "teleop"]
    check(name, bool(moving()) and not moving(t0) and tel[-1]["lx"] == 0 and tel[-1]["az"] == 0, f"moved={len(moving())} after={len(moving(t0))}")
async def main():
    serve(WEB, functools.partial(Q, directory=DIST)); serve(FL, F)
    async with websockets.serve(ws, "127.0.0.1", WS):
        async with async_playwright() as p:
            b = await p.chromium.launch()
            U = f"http://127.0.0.1:{WEB}/?view=robot&robot=127.0.0.1&rosbridge={WS}&launcher=18499&fleet=http://127.0.0.1:{FL}"
            errs = []
            async def page(size=(1500, 900), url=U):
                st.cmds.clear(); st.answer = True; st.state = json.loads(json.dumps(BASE))
                pg = await b.new_page(viewport={"width": size[0], "height": size[1]}); pg.on("pageerror", lambda e: errs.append(str(e)))
                await pg.goto(url); await pg.wait_for_function("document.querySelector('.sb')?.innerText.includes('Connected')"); await asyncio.sleep(.3); return pg
            est = lambda pg: pg.locator(".topbar .estop")
            pg = await page(); pad = pg.get_by_role("button", name="Forward (hold W)")
            await pad.hover(); await pg.mouse.down(); await asyncio.sleep(.3); await pg.mouse.up(); await stopped("pad release")
            st.cmds.clear(); await pg.keyboard.down("w"); await asyncio.sleep(.3); await pg.evaluate("window.dispatchEvent(new Event('blur'))"); await pg.keyboard.down("w"); await stopped("window blur, key still repeating"); await pg.keyboard.up("w")
            st.cmds.clear(); await pad.focus(); await pg.keyboard.down(" "); await asyncio.sleep(.3); await pg.keyboard.press("Tab"); await pg.keyboard.up(" "); await stopped("Space on pad, focus moves away")
            await pg.evaluate("window.dispatchEvent(new Event('blur'))"); await asyncio.sleep(.2)
            st.cmds.clear(); await pg.evaluate("document.activeElement.blur()"); await pg.keyboard.down("w"); await asyncio.sleep(.3); await pg.keyboard.down("Meta"); await stopped("Cmd/Win pressed while driving"); await pg.keyboard.up("Meta"); await pg.keyboard.up("w")
            st.cmds.clear(); await pg.keyboard.down("w"); await asyncio.sleep(.3); st.state.update(state="ERROR", error="estop", estop=True); await stopped("e-stop while holding W")
            check("lift disabled in e-stop", await pg.get_by_role("button", name="Lift up").is_disabled())
            check("dock disabled in e-stop", await pg.get_by_role("button", name="Return to dock").is_disabled())
            t = time.time(); st.state.update(state="IDLE", error="", estop=False); await asyncio.sleep(.3); await pg.keyboard.down("w"); await asyncio.sleep(.4)
            check("no drive after release while W still down", not moving(t)); await pg.keyboard.up("w"); t = time.time(); await pg.keyboard.down("w"); await asyncio.sleep(.3); check("fresh press drives again", bool(moving(t))); await pg.keyboard.up("w")
            st.state.update(state="ERROR", error="task"); await asyncio.sleep(.4); t = time.time(); await pg.keyboard.down("w"); await asyncio.sleep(.3); await pg.keyboard.up("w"); check("can still drive after a failed task", bool(moving(t)))
            t = time.time(); cv = pg.locator(".map__canvas"); await cv.dblclick(position={"x": 200, "y": 200}); await asyncio.sleep(.2); check("no navigate_to queued in ERROR", not [c for q, c in st.cmds if q > t and c["action"] == "navigate_to"])
            st.state.update(state="IDLE", error=""); await pg.close()
            pg = await page((1100, 800)); await pg.get_by_role("tab", name="Robot").click(); pad = pg.get_by_role("button", name="Forward (hold W)"); await asyncio.sleep(.3)
            await pad.hover(); await pg.mouse.down(); await asyncio.sleep(.3); await pg.evaluate("[...document.querySelectorAll('[role=tab]')].find(t=>t.innerText.startsWith('Tasks')).dispatchEvent(new MouseEvent('mousedown',{bubbles:true,button:0}))"); await asyncio.sleep(.4); await pg.mouse.up(); await stopped("pad unmounts while pressed (second finger)"); await pg.close()
            pg = await page(); await pg.keyboard.down("w"); await asyncio.sleep(.3); await pg.evaluate("[...document.querySelectorAll('.wsnav__item')][0].click()"); await stopped("switch to fleet while driving"); await pg.close()
            pg = await page(); await pg.get_by_role("tab", name="Locations").click(); await pg.get_by_role("button", name="Edit R1").click(); await asyncio.sleep(.4)
            x = pg.locator("input[name=x]"); await x.click(); await x.fill(""); await x.press_sequentially("-1.5"); check("type -1.5 in X", await x.input_value() == "-1.5", await x.input_value())
            await pg.locator(".editor button[type=submit]").click(); await asyncio.sleep(.3); u = [c for _, c in st.cmds if c["action"] == "update_locations"]; r = u[-1]["racks"][0] if u else {}; check("saved x, yaw untouched", r.get("x") == -1.5 and r.get("yaw") == 0.0123, r)
            await pg.get_by_role("button", name="Edit R1").click(); await asyncio.sleep(.4); await pg.get_by_role("button", name="Pick on map").click(); st.cmds.clear()
            await pg.locator(".map__canvas").dblclick(position={"x": 250, "y": 250}); await asyncio.sleep(.3); check("double-click while picking does not send the robot", not [c for _, c in st.cmds if c["action"] == "navigate_to"])
            await asyncio.sleep(1.1); await pg.locator(".map__canvas").dblclick(position={"x": 250, "y": 250}); await asyncio.sleep(.3); check("plain double-click still sends it", len([c for _, c in st.cmds if c["action"] == "navigate_to"]) == 1)
            await pg.close()
            for size in ((1500, 900), (1100, 800), (420, 860)):
                pg = await page(size)
                await pg.get_by_role("button", name="Robot stack:").click(); await asyncio.sleep(.4); await pg.screenshot(path=f"{DIST}_sheet{size[0]}.png")
                try: await est(pg).click(timeout=1500)
                except Exception: pass
                check(f"e-stop with stack sheet open, {size[0]} px", any(c["action"] == "estop" for _, c in st.cmds)); await pg.close()
                pg = await page(size); st.state.update(state="ERROR", error="estop", estop=True); await asyncio.sleep(.3); await pg.get_by_role("button", name="Release E-stop").click(); await asyncio.sleep(.4); await pg.screenshot(path=f"{DIST}_dialog{size[0]}.png")
                try: await est(pg).click(timeout=1500)
                except Exception: pass
                check(f"e-stop with dialog open, {size[0]} px", any(c["action"] == "estop" for _, c in st.cmds)); await pg.close()
            pg = await page(); st.answer = False; await est(pg).click(); await asyncio.sleep(2); check("unconfirmed e-stop is reported", "confirm the E-stop" in await pg.inner_text("body")); await pg.close()
            pg = await page(); await est(pg).click(); await asyncio.sleep(2); check("confirmed e-stop: no warning", "confirm the E-stop" not in await pg.inner_text("body")); await pg.close()
            async def fleet(br):
                pg = await br.new_page(viewport={"width": 1500, "height": 900}); await pg.goto(f"http://127.0.0.1:{WEB}/?fleet=http://127.0.0.1:{FL}"); await asyncio.sleep(2.5); return pg
            pg = await fleet(b); await est(pg).click(); await asyncio.sleep(.5); check("fleet e-stop names the unreached robot", "reached 1 of 2" in await pg.inner_text("body"))
            st.fleet_ok = False; await asyncio.sleep(2.5); st.fcmds.clear()
            try: await est(pg).click(timeout=1500)
            except Exception: pass
            await asyncio.sleep(.3); check("fleet e-stop works while polling fails", any(c.get("action") == "estop" for c in st.fcmds)); st.fleet_ok = True; await pg.close(); print("page errors:", errs[:5]); await b.close()
            b = await p.chromium.launch(args=["--disable-3d-apis", "--disable-gpu"]); pg = await fleet(b); check("no WebGL: fleet e-stop still on screen", await est(pg).count() == 1, (await pg.inner_text("body"))[:80].replace("\n", " ")); await pg.screenshot(path=f"{DIST}_nogl.png"); await b.close()
    print(f"{sum(res)}/{len(res)} passed")
asyncio.run(main())
