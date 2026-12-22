/** Just enough of React's hooks to run the data hooks (useROS, useFleet, …) in node. */
let cur = null;

const same = (a, b) => a && b && a.length === b.length && a.every((x, i) => Object.is(x, b[i]));
const slot = (make) => {
  const i = cur.i++;
  if (i === cur.slots.length) cur.slots.push(make());
  return cur.slots[i];
};

export function useState(init) {
  const c = cur;
  const s = slot(() => {
    const cell = { v: typeof init === "function" ? init() : init };
    cell.set = (next) => {
      const v = typeof next === "function" ? next(cell.v) : next;
      if (!Object.is(v, cell.v)) { cell.v = v; c.schedule(); }
    };
    return cell;
  });
  return [s.v, s.set];
}
export const useRef = (v) => slot(() => ({ current: v }));
export function useMemo(fn, deps) {
  const s = slot(() => ({}));
  if (!same(s.deps, deps)) { s.v = fn(); s.deps = deps; }
  return s.v;
}
export const useCallback = (fn, deps) => useMemo(() => fn, deps);
export function useEffect(fn, deps) {
  const s = slot(() => ({ effect: true }));
  if (!deps || !same(s.deps, deps)) { s.next = fn; s.deps = deps; }
}
export const useSyncExternalStore = (_subscribe, get) => get();
export const createContext = (v) => ({ v });
export const useContext = (c) => c.v;

/** Mount a hook; .result is its latest return value. Cleanups run before new effects, as in React. */
export function renderHook(hook, props) {
  const c = { slots: [], i: 0, dirty: false, dead: false };
  const h = { result: null };
  let p = props;
  const render = () => {
    do {
      c.dirty = false;
      c.i = 0;
      cur = c;
      h.result = hook(p);
      cur = null;
      const due = c.slots.filter((s) => s.next);
      due.forEach((s) => { s.stop?.(); s.stop = null; });
      due.forEach((s) => { const fn = s.next; s.next = null; s.stop = fn(); });
    } while (c.dirty);
  };
  c.schedule = () => {
    if (c.dead || c.dirty) return;
    c.dirty = true;
    queueMicrotask(() => { if (c.dirty && !c.dead) render(); });
  };
  h.rerender = (next) => { p = next; render(); };
  h.unmount = () => { c.dead = true; c.slots.forEach((s) => s.stop?.()); };
  render();
  return h;
}
