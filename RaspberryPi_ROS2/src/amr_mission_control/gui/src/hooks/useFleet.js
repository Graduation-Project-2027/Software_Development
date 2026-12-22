/**
 * useFleet — the fleet manager (fleet_server.py on the laptop) or the
 * in-browser FleetPreview, behind one interface. Polls fleet state, keeps the
 * shared layout current, and loads the floor plan the fleet works on.
 */
import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { createHttpFleet } from "../lib/fleetClient";
import { FleetPreview } from "../lib/fleetPreview";
import { gridFromPGM } from "../lib/grid";

const POLL_MS = 250;
const LAYOUT_MS = 2000;
const EMPTY = { robots: [], traffic: { conflicts: [] }, warnings: [], events: [], layout: { rev: 0 } };

export function useFleet(preview) {
  const client = useMemo(() => (preview ? new FleetPreview() : createHttpFleet()), [preview]);
  useEffect(() => { client.start?.(); return () => client.stop?.(); }, [client]);

  const [state, setState] = useState(EMPTY);
  const [status, setStatus] = useState("connecting");
  const [layout, setLayoutState] = useState(null);
  const [maps, setMaps] = useState(null);
  const [floor, setFloor] = useState({ grid: null, name: null, missing: null });
  const failures = useRef(0);
  const clientRef = useRef(client);
  clientRef.current = client;
  const layoutSeq = useRef(0); // bumped by every save, so a read that started before it is dropped
  const setLayout = useCallback((l) => { layoutSeq.current += 1; setLayoutState(l); }, []);

  // Fleet state, polled. Poses are smoothed in the scene, not here.
  useEffect(() => {
    let alive = true, timer = null;
    setStatus("connecting");
    setState(EMPTY);
    // Never show, or save back, the layout and maps of the other mode (Preview or live).
    setLayout(null);
    setMaps(null);
    const poll = async () => {
      try {
        const s = await client.state();
        if (!alive) return;
        failures.current = 0;
        setState(s);
        setStatus("online");
      } catch {
        if (!alive) return;
        failures.current += 1;
        if (failures.current >= 2) setStatus("offline");
      }
      if (alive) timer = setTimeout(poll, failures.current ? Math.min(4000, 500 * failures.current) : POLL_MS);
    };
    poll();
    return () => { alive = false; clearTimeout(timer); };
  }, [client, setLayout]);

  const rev = state.layout?.rev ?? 0;
  const refreshLayout = useCallback(() => {
    const seq = layoutSeq.current;
    return client.getLayout().then((l) => {
      if (clientRef.current !== client || layoutSeq.current !== seq) return;
      setLayoutState((old) => (JSON.stringify(old) === JSON.stringify(l) ? old : l));
    }).catch(() => {});
  }, [client]);
  // Polled as well as fetched on a new rev: robots moving racks change the
  // occupancy without a new rev, and saves send the whole layout back.
  useEffect(() => {
    if (status !== "online") return undefined;
    refreshLayout();
    const id = setInterval(refreshLayout, LAYOUT_MS);
    return () => clearInterval(id);
  }, [rev, status, refreshLayout]);

  const refreshMaps = useCallback(
    () => client.maps().then((m) => { if (clientRef.current === client) setMaps(m); }).catch(() => {}),
    [client],
  );
  useEffect(() => {
    if (status !== "online") return undefined;
    refreshMaps();
    const id = setInterval(refreshMaps, 5000);
    return () => clearInterval(id);
  }, [status, refreshMaps]);

  // The floor plan: the layout's map, else the map most of the fleet runs.
  const fleetMap = useMemo(() => {
    if (layout?.map) return layout.map;
    const counts = {};
    state.robots.forEach((r) => {
      if (r.adopted && r.stack?.running && r.stack.map) counts[r.stack.map] = (counts[r.stack.map] || 0) + 1;
    });
    return Object.entries(counts).sort((a, b) => b[1] - a[1])[0]?.[0] || null;
  }, [layout?.map, state.robots]);
  const libEntry = maps?.library.find((m) => m.name === fleetMap);
  const libKey = libEntry ? `${libEntry.name}:${libEntry.fingerprint}` : null;
  useEffect(() => {
    if (!fleetMap) { setFloor({ grid: null, name: null, missing: null }); return undefined; }
    if (!maps) return undefined;
    if (!libEntry) { setFloor({ grid: null, name: fleetMap, missing: fleetMap }); return undefined; }
    let alive = true;
    client.pgm(libEntry.name)
      .then((buf) => { if (alive) setFloor({ grid: gridFromPGM(buf, libEntry), name: libEntry.name, missing: null }); })
      .catch(() => { if (alive) setFloor({ grid: null, name: fleetMap, missing: fleetMap }); });
    return () => { alive = false; };
    // libKey captures the entry identity; libEntry itself changes every poll.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [client, fleetMap, libKey, !!maps]);

  const act = useCallback(async (fn) => {
    const res = await fn(client);
    client.state().then((s) => { if (clientRef.current === client) setState(s); }).catch(() => {});
    return res;
  }, [client]);

  return { client, preview, status, state, layout, setLayout, refreshLayout, maps, refreshMaps, floor, fleetMap, act };
}
