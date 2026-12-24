// Runs the script of the demo page with a pretend browser that notes where
// everything is drawn. Start all tests from the repo folder with:  node --test

import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import vm from 'node:vm';

const read = file => readFileSync(new URL(`../${file}`, import.meta.url), 'utf8');
const html = read('demo/arm_demo.html');
const L1 = 120, L2 = 90;
const toDeg = 180 / Math.PI;

// A canvas that only remembers the circles, arcs and boxes, in pixels of the page
function pretendCanvas() {
  let m = [1, 0, 0, 1, 0, 0];
  const saved = [];
  const place = (x, y) => ({ x: m[0] * x + m[2] * y + m[4], y: m[1] * x + m[3] * y + m[5] });
  const combine = (a, b, c, d, e, f) => {
    m = [m[0] * a + m[2] * b, m[1] * a + m[3] * b, m[0] * c + m[2] * d, m[1] * c + m[3] * d,
         m[0] * e + m[2] * f + m[4], m[1] * e + m[3] * f + m[5]];
  };
  const drawn = { arcs: [], corners: [] };
  const known = {
    save: () => saved.push([...m]),
    restore: () => { if (saved.length) m = saved.pop(); },
    scale: (x, y) => combine(x, 0, 0, y, 0, 0),
    translate: (x, y) => combine(1, 0, 0, 1, x, y),
    rotate: a => combine(Math.cos(a), Math.sin(a), -Math.sin(a), Math.cos(a), 0, 0),
    clearRect: () => { drawn.arcs.length = 0; drawn.corners.length = 0; },
    arc: (x, y, r, from, to) => drawn.arcs.push({ ...place(x, y), r: r * Math.hypot(m[0], m[1]),
      from: place(x + r * Math.cos(from), y + r * Math.sin(from)),
      to: place(x + r * Math.cos(to), y + r * Math.sin(to)) }),
    arcTo: (x, y) => drawn.corners.push(place(x, y)),
    startAgain: () => { m = [1, 0, 0, 1, 0, 0]; },
    drawn,
  };
  return new Proxy(known, { get: (o, key) => o[key] ?? (() => {}), set: (o, key, value) => { o[key] = value; return true; } });
}

// Opens the page in a drawing area of the given size
function openPage(width = 1000, height = 752) {
  const elements = {}, pen = pretendCanvas(), frames = [], windowEvents = {};
  const element = id => {
    const listeners = {};
    return {
      id, style: {}, textContent: '', innerHTML: '', className: '', value: '4',
      clientWidth: width, clientHeight: height, offsetWidth: 80,
      classList: { toggle() {}, add() {}, remove() {} },
      getContext: () => pen,
      getBoundingClientRect: () => ({ left: 0, top: 0, width, height }),
      appendChild(child) { elements[child.id] = child; },
      addEventListener(name, listener) { listeners[name] = listener; },
      send(name, event) { listeners[name]({ preventDefault() {}, ...event }); },
      // A new size also clears what was set on the pen, as in a real browser
      set width(_) { pen.startAgain(); }, get width() { return width; },
      set height(_) { pen.startAgain(); }, get height() { return height; },
    };
  };
  const document = {
    getElementById: id => elements[id] ??= element(id),
    createElement: () => element(''),
  };
  const context = vm.createContext({ document, Math, console, requestAnimationFrame: next => frames.push(next),
    addEventListener: (name, listener) => { windowEvents[name] = listener; } });
  context.window = context;
  for (const [, script] of html.matchAll(/<script>([\s\S]*?)<\/script>/g)) vm.runInContext(script, context);

  let time = 0;
  const page = {
    el: document.getElementById,
    state: vm.runInContext('state', context),
    waypoints: vm.runInContext('WAYPOINTS', context),
    wait(ms) {
      for (const end = time + ms; time < end;) { time += 16; frames.shift()(time); }
      return page;
    },
    press(label) {
      const [, action] = html.match(new RegExp(`<button[^>]*onclick="([^"]+)"[^>]*>${label}`));
      vm.runInContext(action, context);
      return page;
    },
    chooseWaypoint(letter) {
      elements[`wp-${page.waypoints.findIndex(wp => wp.label === letter)}`].onclick();
      return page;
    },
    drawn: radius => {
      const found = pen.drawn.arcs.filter(arc => Math.abs(arc.r - radius * page.zoom()) < 0.01);
      return found[0];
    },
    corners: () => pen.drawn.corners,
    zoom: () => vm.runInContext('typeof zoom === "undefined" ? 1 : zoom', context),
    shoulder: () => page.drawn(22), elbow: () => page.drawn(18), tip: () => page.drawn(12), target: () => page.drawn(8),
    drag(points) {
      const at = ({ x, y }) => ({ clientX: page.shoulder().x + x * 2 * page.zoom(),
                                  clientY: page.shoulder().y - y * 2 * page.zoom() });
      page.el('canvasWrap').send('mousedown', at(points[0]));
      page.wait(300);
      for (const point of points) { page.el('canvasWrap').send('mousemove', at(point)); page.wait(100); }
      page.el('canvasWrap').send('mouseup', {});
      return page.wait(1500);
    },
    position: () => ({ x: page.state.target.x, y: page.state.target.y }),
    numbers: () => ({ t1: parseFloat(page.el('valT1').textContent), t2: parseFloat(page.el('valT2').textContent) }),
    bar(id) {
      const { width = '0', marginLeft = '0' } = page.el(id).style;
      return { start: parseFloat(marginLeft), length: parseFloat(width) };
    },
  };
  page.wait(1000);
  return page;
}

// Positive when the elbow is drawn above the line from the shoulder to the tip
function elbowAboveLine(page) {
  const s = page.shoulder(), e = page.elbow(), t = page.tip();
  return ((t.x - s.x) * (s.y - e.y) - (e.x - s.x) * (s.y - t.y)) / Math.hypot(t.x - s.x, t.y - s.y);
}

test('the arm is drawn with its tip on the target', () => {
  const page = openPage();
  for (const { label } of page.waypoints) {
    page.chooseWaypoint(label).wait(1500);
    assert.ok(Math.hypot(page.tip().x - page.target().x, page.tip().y - page.target().y) < 1, label);
  }
});

test('Elbow UP draws the elbow above the line to the target, DOWN below it', () => {
  const page = openPage();
  for (const letter of ['A', 'B', 'C', 'D', 'E', 'F']) {
    page.press('Reset').chooseWaypoint(letter).wait(1500);
    assert.match(page.el('btnElbow').textContent || 'Elbow: UP', /UP/);
    assert.ok(elbowAboveLine(page) > 20, `${letter}: UP is drawn below the line`);
    page.press('Elbow').wait(1500);
    assert.match(page.el('btnElbow').textContent, /DOWN/);
    assert.match(page.el('elbowSide').textContent, /DOWN/i);
    assert.ok(elbowAboveLine(page) < -20, `${letter}: DOWN is drawn above the line`);
  }
});

test('the page and the sketch use the same points and the same numbers', () => {
  const sketch = read('inverse_kinematics_arm/inverse_kinematics_arm.ino');
  const points = [...sketch.matchAll(/^\s*\{\s*(-?[\d.]+),\s*(-?[\d.]+)\s*\}/gm)].map(([, x, y]) => [Number(x), Number(y)]);
  const page = openPage();
  assert.equal(points.length, 5);
  assert.deepEqual(Array.from(page.waypoints.slice(0, 5), wp => [wp.x, wp.y]), points);

  // The first point, as printed in the README
  const { t1, t2 } = page.numbers();
  assert.deepEqual([t1, t2], [58.4, -72.8]);
});

test('the base stands under the shoulder', () => {
  const page = openPage();
  const { x, y } = page.shoulder();
  const near = page.corners().filter(corner => Math.abs(corner.x - x) <= 41 && corner.y - y > 3 && corner.y - y < 23);
  assert.ok(near.length >= 4, 'no base is drawn around the shoulder');
});

test('the drawn angles run from the axis to link 1 and from link 1 to link 2', () => {
  const page = openPage();
  const direction = (from, to) => Math.atan2(from.y - to.y, to.x - from.x) * toDeg;
  for (const button of ['Reset', 'Elbow']) {
    page.press(button).wait(1500);
    const s = page.shoulder(), e = page.elbow(), t = page.tip(), atShoulder = page.drawn(38), atElbow = page.drawn(28);
    const same = (a, b, what) => assert.ok(Math.abs(a - b) < 1, `${button}, ${what}: ${a} is not ${b}`);
    same(direction(s, atShoulder.from), 0, 'start at the shoulder');
    same(direction(s, atShoulder.to), direction(s, e), 'end at the shoulder');
    same(direction(e, atElbow.from), direction(s, e), 'start at the elbow');
    same(direction(e, atElbow.to), direction(e, t), 'end at the elbow');
  }
});

test('both bars show their angle, whatever its sign', () => {
  const page = openPage();
  // The middle of the bar is 0 degrees, the ends are -180 and 180
  const check = when => {
    const { t1, t2 } = page.numbers();
    for (const [id, angle] of [['bar1', t1], ['bar2', t2]]) {
      const { start, length } = page.bar(id);
      const from = Math.min(0, angle) / 3.6 + 50;
      assert.ok(Math.abs(length - Math.abs(angle) / 3.6) < 0.1, `${when}: ${id} is ${length}% long at ${angle} degrees`);
      assert.ok(Math.abs(start - from) < 0.1, `${when}: ${id} starts at ${start}% at ${angle} degrees`);
    }
  };
  check('start');
  page.press('Elbow').wait(1500); check('other elbow');
  page.drag([{ x: -100, y: -60 }]); check('behind the arm');
  page.press('Elbow').wait(1500); check('behind the arm, first elbow');
});

test('the angles do not add up when the target goes round and round', () => {
  const page = openPage();
  const circles = Array.from({ length: 4 * 24 + 1 }, (_, i) => ({ x: 150 * Math.cos(i / 24 * 2 * Math.PI), y: 150 * Math.sin(i / 24 * 2 * Math.PI) }));
  for (const points of [circles, [...circles].reverse()]) {
    page.drag(points);
    for (const angle of [page.state.current.theta1, page.state.current.theta2]) {
      assert.ok(Math.abs(angle * toDeg) <= 180.0001, `${angle * toDeg} degrees after going round`);
    }
    const { t1, t2 } = page.numbers();
    assert.ok(Math.abs(page.state.current.theta1 * toDeg - t1) < 1 && Math.abs(page.state.current.theta2 * toDeg - t2) < 1);
  }
  page.press('Reset').wait(1500);
  assert.ok(Math.abs(page.state.current.theta1 * toDeg - 58.4) < 0.5);
});

test('Auto starts where the target is and brings the tip to every point, at any speed', () => {
  for (const speed of ['1', '4', '10']) {
    const page = openPage();
    page.el('speedSlider').value = speed;
    page.chooseWaypoint('C').wait(1500);
    page.press('Auto');
    const missed = {};
    for (let ms = 0, last = page.position(); ms < 20000; ms += 16) {
      page.wait(16);
      assert.ok(far(page.position(), last) < 40, `speed ${speed}: the target jumped by ${far(page.position(), last)} mm`);
      last = page.position();
      for (const point of page.waypoints) {
        missed[point.label] = Math.min(missed[point.label] ?? Infinity, far(point, tipInMm(page)));
      }
    }
    for (const [label, mm] of Object.entries(missed)) assert.ok(mm < 2, `speed ${speed}: ${label} missed by ${mm} mm`);
  }
});

test('in Auto, a chosen point is the next one', () => {
  const page = openPage();
  page.press('Auto').wait(300);
  page.chooseWaypoint('E');
  let steps = 0;
  do {
    page.wait(16);
    for (const { label, x, y } of page.waypoints) {
      assert.ok(label === 'E' || far(page.position(), { x, y }) > 1, `went to ${label} first`);
    }
  } while (far(page.position(), { x: 60, y: 60 }) > 0 && ++steps < 200);
  assert.equal(far(page.position(), { x: 60, y: 60 }), 0);
});

test('the marked waypoint is the one the target is on, in Auto the next one', () => {
  const page = openPage();
  const marked = () => Array.from(page.waypoints).filter((_, i) => page.el(`wp-${i}`).className.includes('active'))
    .map(wp => wp.label).join();
  assert.equal(marked(), 'A');
  page.chooseWaypoint('C');              assert.equal(marked(), 'C');
  page.drag([{ x: 100, y: 50 }]);        assert.equal(marked(), '');
  page.press('Auto').wait(100);          assert.equal(marked(), 'C');
  page.press('Manual').wait(100);        assert.equal(marked(), '');
  page.press('Auto');                    assert.equal(marked(), 'C');
  page.press('Reset');                   assert.equal(marked(), 'A');
  page.press('Auto');                    assert.equal(marked(), 'B');
});

function far(a, b) {
  return Math.hypot(a.x - b.x, a.y - b.y);
}

function tipInMm(page) {
  const s = page.shoulder(), t = page.tip(), size = 2 * page.zoom();
  return { x: (t.x - s.x) / size, y: (s.y - t.y) / size };
}

test('the page reaches exactly as far as the arm', () => {
  const page = openPage();
  for (const [x, y, reachable] of [[0, 210, true], [30, 0, true], [210, 0, true], [0, 211, false], [29, 0, false], [0, 0, false]]) {
    page.state.target = { x, y };
    page.wait(50);
    assert.equal(page.el('valStatus').textContent, reachable ? 'REACHABLE' : 'OUT OF RANGE', `${x}, ${y}`);
  }
});

test('the whole reach above the shoulder fits on every screen, and touching works', () => {
  for (const [name, width, height] of [['phone', 390, 439], ['small phone', 320, 300], ['phone on its side', 564, 342],
                                       ['tablet', 768, 532], ['laptop', 1086, 572], ['desktop', 1000, 752]]) {
    const page = openPage(width, height);
    const { x, y } = page.shoulder(), reach = (L1 + L2) * 2 * page.zoom();
    assert.ok(x - reach >= -0.5 && x + reach <= width + 0.5 && y - reach >= 0, `${name}: the arm does not fit`);
    assert.ok(reach > Math.min(width / 2, height * 0.64) * 0.85, `${name}: the arm is drawn too small`);

    page.el('canvasWrap').send('touchstart', { touches: [{ clientX: x, clientY: y - reach / 2 }] });
    page.wait(1500);
    assert.ok(Math.hypot(page.state.target.x, page.state.target.y - 105) < 0.01, name);
    const label = page.el('crosshairLabel').style;
    assert.ok(parseFloat(label.left) + 90 <= width && parseFloat(label.top) >= 30, `${name}: the coordinates are cut off`);
    assert.ok(Math.hypot(page.tip().x - x, page.tip().y - (y - reach / 2)) < 1, name);
  }
});

test('the start page for GitHub Pages leads to the demo', () => {
  const targets = [...read('index.html').matchAll(/(?:url=|href=")([^"]+)"/g)].map(found => found[1]);
  assert.equal(targets.length, 2);
  for (const target of targets) assert.equal(read(target), html);
});
