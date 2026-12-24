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
