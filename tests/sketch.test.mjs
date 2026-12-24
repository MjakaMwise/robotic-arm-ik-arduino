// Runs the sketch on this computer with a pretend Uno and two pretend servos,
// and checks where the tip of the arm really ends up.
// Start all tests from the repo folder with:  node --test

import { test, before, after } from 'node:test';
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';

const here = fileURLToPath(new URL('.', import.meta.url));
const sketchFile = join(here, '../inverse_kinematics_arm/inverse_kinematics_arm.ino');
const L1 = 120, L2 = 90;               // mm, as in the README
const toRad = Math.PI / 180;

// How the two servos are mounted, from docs/WIRING.md
const MOUNTING = {
  up:   { link1LevelAt: 0,  link2StraightAt: 180 },
  down: { link1LevelAt: 90, link2StraightAt: 0 },
};

let folder;
const program = {};

before(() => {
  const compiler = [process.env.CXX, 'g++', 'clang++']
    .find(name => name && spawnSync(name, ['--version']).status === 0);
  assert.ok(compiler, 'These tests need a C++ compiler. Install g++ or clang++ and try again.');

  folder = mkdtempSync(join(tmpdir(), 'arm-'));
  const sketch = readFileSync(sketchFile, 'utf8');
  for (const side of ['up', 'down']) {
    const setting = `const bool ELBOW_UP = ${side === 'up'};`;
    const copy = sketch.replace(/const bool ELBOW_UP = \w+;/, setting);
    assert.ok(copy.includes(setting), 'The ELBOW_UP setting is missing from the sketch.');
    const file = join(folder, `${side}.ino`);
    writeFileSync(file, copy);
    program[side] = join(folder, side);
    const build = spawnSync(compiler, ['-std=c++17', '-O1', `-I${join(here, 'simulated_uno')}`,
      `-DSKETCH="${file}"`, join(here, 'simulated_uno/simulated_uno.cpp'), '-o', program[side]],
      { encoding: 'utf8' });
    assert.equal(build.status, 0, build.stderr);
  }
});

after(() => rmSync(folder, { recursive: true, force: true }));

// Gives the pretend Uno some instructions. Returns one entry per instruction:
// what the sketch printed, both servo angles, and the biggest jump in one step.
function run(instructions, side = 'up') {
  const result = spawnSync(program[side], { input: instructions.join('\n') + '\n', encoding: 'utf8',
    maxBuffer: 64 * 1024 * 1024, timeout: 60000 });
  assert.equal(result.status, 0, result.stdout.slice(-300));
  const entries = [];
  let text = '';
  for (const line of result.stdout.split('\n')) {
    if (line.startsWith('@ ')) {
      const [, ms, s1, s2, jump] = line.split(' ').map(Number);
      entries.push({ text: text.trim(), ms, s1, s2, jump });
      text = '';
    } else {
      text += line + '\n';
    }
  }
  assert.equal(entries.length, instructions.length);
  return entries;
}

// Where the tip is when the servos stand at these angles
function tip({ s1, s2 }, side) {
  const link1 = (s1 - MOUNTING[side].link1LevelAt) * toRad;
  const link2 = link1 + (s2 - MOUNTING[side].link2StraightAt) * toRad;
  return { x: L1 * Math.cos(link1) + L2 * Math.cos(link2), y: L1 * Math.sin(link1) + L2 * Math.sin(link2),
           elbowHeight: L1 * Math.sin(link1) };
}

function missedBy(entry, target, side) {
  const { x, y } = tip(entry, side);
  return Math.hypot(x - target.x, y - target.y);
}

// Can a pair of servo angles reach the point? Worked out in another way than in the
// sketch: the elbow must be 120 mm from the shoulder and 90 mm from the target, so it
// sits where two circles cross. That gives at most two places for the elbow.
function canBeReached({ x, y }, side) {
  const d = Math.hypot(x, y);
  if (d > L1 + L2 || d < L1 - L2) return false;
  const along = (d * d + L1 * L1 - L2 * L2) / (2 * d);
  const across = Math.sqrt(Math.max(0, L1 * L1 - along * along));
  return [1, -1].some(way => {
    const ex = (x * along - way * y * across) / d;
    const ey = (y * along + way * x * across) / d;
    const link1 = Math.atan2(ey, ex) / toRad;
    const bend = Math.atan2(y - ey, x - ex) / toRad - link1;
    const fits = (angle, zeroAt) => [-360, 0, 360]
      .some(turn => Math.round(angle + turn + zeroAt) >= 0 && Math.round(angle + turn + zeroAt) <= 180);
    return fits(link1, MOUNTING[side].link1LevelAt) && fits(bend, MOUNTING[side].link2StraightAt);
  });
}

test('the tour brings the tip to all five waypoints', () => {
  const pause = 2820;                               // one move and one rest
  const stops = run(['wait 1600', ...Array(5).fill(`wait ${pause}`)]).slice(1);
  const visited = stops.map(stop => {
    const [, x, y] = stop.text.match(/x=(-?[\d.]+) mm {2}y=(-?[\d.]+) mm/);
    const target = { x: Number(x), y: Number(y) };
    assert.ok(missedBy(stop, target, 'up') < 2.7, `${x}, ${y} missed by ${missedBy(stop, target, 'up')} mm`);
    return `${x} ${y}`;
  });
  assert.equal(new Set(visited).size, 5);
});

for (const side of ['up', 'down']) {
  test(`every point is either reached or refused (elbow ${side})`, () => {
    const points = [];
    for (let x = -215; x <= 215; x += 5) for (let y = -215; y <= 215; y += 5) points.push({ x, y });
    const entries = run(['type home', ...points.map(p => `type ${p.x} ${p.y}`)], side);

    let reached = 0;
    points.forEach((point, i) => {
      const before = entries[i], now = entries[i + 1];
      const name = `(${point.x}, ${point.y})`;
      if (now.text.includes('[DONE]')) {
        reached++;
        assert.ok(missedBy(now, point, side) < 2.7, `${name} missed by ${missedBy(now, point, side)} mm`);
      } else {
        assert.match(now.text, /UNREACHABLE/, name);
        assert.deepEqual([now.s1, now.s2], [before.s1, before.s2], `${name} was refused, but the arm moved`);
      }
      assert.equal(now.text.includes('[DONE]'), canBeReached(point, side), `${name}: ${now.text}`);
      // Whole degrees are as exact as a servo gets, and the arm glides in small steps
      assert.ok(now.jump <= 5, `${name}: a servo jumped ${now.jump} degrees at once`);
    });
    assert.ok(reached > 2500, `only ${reached} points reached`);
  });
}

test('all points in front of the shoulder can be reached, with the elbow above it', () => {
  const points = [];
  for (let x = 0; x <= 210; x += 10) for (let y = 0; y <= 210; y += 10) {
    if (Math.hypot(x, y) >= 30 && Math.hypot(x, y) <= 210) points.push({ x, y });
  }
  run(points.map(p => `type ${p.x} ${p.y}`)).forEach((entry, i) => {
    assert.match(entry.text, /\[DONE\]/, `${points[i].x}, ${points[i].y}`);
    assert.ok(tip(entry, 'up').elbowHeight >= 0, `${points[i].x}, ${points[i].y}: the elbow is below the shoulder`);
  });
});

test('x and y can be typed in several ways', () => {
  const lines = ['120 60', '120,60', '120, 60', '  120   60  ', 'x=120 y=60', 'X = 120, Y = 60', '+120.0 60.00'];
  for (const entry of run(['type 60 120', ...lines.map(line => `type ${line}`)]).slice(1)) {
    assert.match(entry.text, /x=120\.0 mm {2}y=60\.0 mm/);
    assert.ok(missedBy(entry, { x: 120, y: 60 }, 'up') < 2.7);
  }
});

test('a line that cannot be read moves nothing and says what to type', () => {
  const lines = ['hello', '120', 'x=120', '12a 40', '40 12a', '1 2 3', '--5 80', '1.2.3 80', '1e2 50', 'nan 80',
    'inf 80', '0x64 80', '120;60', '120-60',
    '0'.repeat(26) + '120 60'];                     // one character too long: must not become "120 6"
  const [start, ...answers] = run(['type 120 60', ...lines.map(line => `type ${line}`)]);
  answers.forEach((entry, i) => {
    assert.match(entry.text, /REFUSED.*\n.*for example: 120 60/, lines[i]);
    assert.deepEqual([entry.s1, entry.s2], [start.s1, start.s2], `"${lines[i]}" moved the arm`);
  });
});

test('typing stops the tour, home goes to 90 and 90, auto starts the tour again', () => {
  const [typed, later, home, auto, touring] =
    run(['type 120 60', 'wait 20000', 'type home', 'type auto', 'wait 1000']);
  assert.deepEqual([later.s1, later.s2], [typed.s1, typed.s2]);
  assert.deepEqual([home.s1, home.s2], [90, 90]);
  assert.match(auto.text, /AUTO/);
  assert.match(touring.text, /Waypoint/);
  assert.notDeepEqual([touring.s1, touring.s2], [90, 90]);
});

test('without Enter nothing moves, and the arm asks for it', () => {
  const [start, waiting, sent] = run(['type home', 'keys 120 6', 'wait 5000', 'type 0'])
    .filter((_, i) => i !== 1);
  assert.match(waiting.text, /Waiting for Enter/);
  assert.deepEqual([waiting.s1, waiting.s2], [start.s1, start.s2]);
  assert.ok(missedBy(sent, { x: 120, y: 60 }, 'up') < 2.7);
});

// The first block of code under a heading of the README
function readmeBlock(heading, language = '') {
  const readme = readFileSync(join(here, '../README.md'), 'utf8').replaceAll('\r', '');
  const section = readme.split(`\n### ${heading}\n`)[1];
  return section.split(`\n\`\`\`${language}\n`)[1].split('\n```')[0];
}

test('the README shows what the sketch really prints', () => {
  const [tour] = run(['wait 6500']);
  assert.ok((tour.text + '\n').startsWith(readmeBlock('Expected Serial Monitor Output') + '\n'), tour.text);
  const [, refused] = run(['type home', 'type 300 0']);
  assert.equal(refused.text, readmeBlock('Send Your Own Target'));
});

test('the README check with forward kinematics is right', () => {
  const block = readmeBlock('Verifying the Output with Forward Kinematics');
  const [theta1, sum] = [...block.matchAll(/cos\((-?[\d.]+)\)/g)].map(found => found[1] * toRad);
  const [x, y] = [...block.matchAll(/= +(-?[\d.]+) mm/g)].map(found => Number(found[1]));
  assert.ok(Math.abs(L1 * Math.cos(theta1) + L2 * Math.cos(sum) - x) < 0.06, `x = ${x}`);
  assert.ok(Math.abs(L1 * Math.sin(theta1) + L2 * Math.sin(sum) - y) < 0.06, `y = ${y}`);
  assert.ok(Math.hypot(x - 150, y - 80) < 0.3);
});
