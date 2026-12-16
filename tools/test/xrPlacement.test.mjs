// Tests for src/xrPlacement.ts (where the viewer stands in the scene during 立体表示).
//
//   npm test
import assert from 'node:assert/strict';
import { mkdirSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';
import { test } from 'node:test';

const here = dirname(fileURLToPath(import.meta.url));
const out = join(here, '.out');
mkdirSync(out, { recursive: true });
const esbuild = await import('esbuild');
await esbuild.build({
  entryPoints: [resolve(here, '../../src/xrPlacement.ts')],
  bundle: true,
  format: 'esm',
  platform: 'node',
  outfile: join(out, 'xrPlacement.mjs'),
  logLevel: 'silent',
});
const { xrModeFromUrl, placeRig, liftAfterZoom } = await import(pathToFileURL(join(out, 'xrPlacement.mjs')).href);

// A PMX-sized model: 20 units tall, standing on y = 0, a little off-center
const box = { min: [-3, 0, 1], max: [5, 20, 3] };
const near = (actual, expected) => {
  assert.equal(actual.length, expected.length);
  actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 1e-9, `${actual} != ${expected}`));
};

test('a headset unless the URL asks for a small display', () => {
  assert.equal(xrModeFromUrl(''), 'headset');
  assert.equal(xrModeFromUrl('?foo=1'), 'headset');
  assert.equal(xrModeFromUrl('?xr'), 'headset');
  assert.equal(xrModeFromUrl('?foo=1&xr=1'), 'headset');
  assert.equal(xrModeFromUrl('?xr=display'), 'display');
});

test('headset: the model is 1 m tall, 1.2 m in front, standing on the floor', () => {
  const p = placeRig(box, 'headset', 0, 1, true);
  assert.equal(p.scale, 20);
  near(p.position, [1, 0, 2 + 24]);
});

test('headset: turning moves the viewer around the model', () => {
  const p = placeRig(box, 'headset', Math.PI / 2, 1, true);
  assert.equal(p.yaw, Math.PI / 2);
  near(p.position, [1 + 24, 0, 2]);
});

test('zoom makes the model bigger without moving it', () => {
  const p = placeRig(box, 'headset', 0, 2, true);
  assert.equal(p.scale, 10);
  near(p.position, [1, 0, 2 + 12]);
});

test('headset without a floor: the origin is at eye height, assumed 1 m up', () => {
  const p = placeRig(box, 'headset', 0, 1, false);
  near(p.position, [1, 20, 2 + 24]);
});

test('display: the model is 10 cm tall, centered on the origin', () => {
  const p = placeRig(box, 'display', 1, 1, false);
  assert.ok(Math.abs(p.scale - 200) < 1e-9);
  near(p.position, [1, 10, 2]);
});

test('raising the viewpoint lowers the model by the same real distance', () => {
  // 0.5 m up at 20 units per meter: the viewer is 10 units higher in the scene
  near(placeRig(box, 'headset', 0, 1, true, 0.5).position, [1, 10, 2 + 24]);
  near(placeRig(box, 'headset', 0, 2, true, 0.5).position, [1, 5, 2 + 12]);
  near(placeRig(box, 'display', 0, 1, false, -0.01).position, [1, 10 - 2, 2]);
  // Not given: the same as 0
  near(placeRig(box, 'headset', 0, 1, true).position, placeRig(box, 'headset', 0, 1, true, 0).position);
});

test('resizing keeps the part of the model at eye height at eye height', () => {
  // The scene height seen at eye level (eyes 1.6 m above the floor) before and after doubling
  const eye = 1.6;
  const sceneAtEye = (zoom, lift) => {
    const p = placeRig(box, 'headset', 0, zoom, true, lift);
    return p.position[1] + eye * p.scale;
  };
  for (const lift of [0, -0.9, 0.5]) {
    const after = liftAfterZoom(lift, eye, 2);
    assert.ok(Math.abs(sceneAtEye(2, after) - sceneAtEye(1, lift)) < 1e-9);
  }
  // Without a floor the model's feet are 1 m below the origin, which is at the eyes
  const p1 = placeRig(box, 'headset', 0, 1, false, 0.2);
  const p2 = placeRig(box, 'headset', 0, 0.5, false, liftAfterZoom(0.2, 1, 0.5));
  assert.ok(Math.abs(p1.position[1] - p2.position[1]) < 1e-9);
  // A small display resizes around its center: nothing to correct
  assert.equal(liftAfterZoom(0.3, 0, 2), 0.6);
});

test('flat and empty models still give a usable scale', () => {
  const flat = placeRig({ min: [0, 0, 0], max: [4, 0, 2] }, 'headset', 0, 1, true);
  assert.equal(flat.scale, 4);
  const point = placeRig({ min: [0, 0, 0], max: [0, 0, 0] }, 'headset', 0, 1, true);
  assert.equal(point.scale, 1);
});
