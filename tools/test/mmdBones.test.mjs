// Tests for src/mmdBones.ts (which PMX bone is which glTF node).
//
//   npm test
//
// To check real files as well, pass GLB files converted by mmd2gltf:
//   npm test -- <new.glb> [<old.glb> ...]
// A file with extras.mmd.bones is read both ways (with the array, and with the array removed as
// in files converted before 2026-08-17) and both must give the same bones.
import assert from 'node:assert/strict';
import { openSync, readSync, closeSync, mkdirSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';
import { test } from 'node:test';

const here = dirname(fileURLToPath(import.meta.url));
const out = join(here, '.out');
mkdirSync(out, { recursive: true });
const esbuild = await import('esbuild');
await esbuild.build({
  entryPoints: [resolve(here, '../../src/mmdBones.ts')],
  bundle: true,
  format: 'esm',
  platform: 'node',
  outfile: join(out, 'mmdBones.mjs'),
  logLevel: 'silent',
});
const { readMmdBones } = await import(pathToFileURL(join(out, 'mmdBones.mjs')).href);

// A small model the way mmd2gltf writes it: the bones are nodes 0..n-1 in PMX order, then the
// mesh node (named like the model) and the skeleton root.
//   0 センター ─ 1 上半身 ─ 2 頭 ─ 3 髪
//   4 全ての親 (a second root, declared after its "children" to keep the order non-trivial)
function model({ withBones }) {
  const pmxBones = [
    { name: 'センター', parent: -1, layer: 0 },
    { name: '上半身', parent: 0, layer: 0 },
    { name: '頭', parent: 1, layer: 0 },
    { name: '髪', parent: 2, layer: 1 },
    { name: '全ての親', parent: -1, layer: 0 },
  ];
  const nodes = pmxBones.map((b) => ({ name: b.name, extras: { mmd: { flags: 27, layer: b.layer } } }));
  pmxBones.forEach((b, i) => {
    if (b.parent >= 0) (nodes[b.parent].children ??= []).push(i);
  });
  nodes.push({ name: 'モデル', mesh: 0, skin: 0 });
  nodes.push({ name: 'モデル_skeleton', children: [0, 4] });
  const mmd = {
    unitScale: 0.08,
    rigidBodies: [
      { name: '頭', bone: 2, mode: 0 },
      { name: '髪', bone: 3, mode: 1 },
    ],
    joints: [],
  };
  if (withBones) mmd.bones = pmxBones.map((b) => ({ name: b.name, nameEn: '', flags: 27, parent: b.parent }));
  return { nodes, skins: [{ joints: [0, 1, 2, 3, 4], skeleton: 6 }], extras: { mmd } };
}

const expected = [
  { name: 'センター', parent: -1, node: 0 },
  { name: '上半身', parent: 0, node: 1 },
  { name: '頭', parent: 1, node: 2 },
  { name: '髪', parent: 2, node: 3 },
  { name: '全ての親', parent: -1, node: 4 },
];
const core = (bones) => bones?.map(({ name, parent, node }) => ({ name, parent, node }));

test('extras.mmd.bones is read as before', () => {
  assert.deepEqual(core(readMmdBones(model({ withBones: true }))), expected);
});

test('without extras.mmd.bones the bones come from the skin (files converted before 2026-08-17)', () => {
  const bones = readMmdBones(model({ withBones: false }));
  assert.deepEqual(core(bones), expected);
  assert.deepEqual(bones.map((b) => b.deformLayer), [0, 0, 0, 1, 0]);
});

test('without bones, a skin too short for the rigid bodies gives no bones', () => {
  const json = model({ withBones: false });
  json.extras.mmd.rigidBodies.push({ name: '範囲外', bone: 5, mode: 1 });
  assert.equal(readMmdBones(json), null);
});

test('without bones and without a skin there are no bones', () => {
  const json = model({ withBones: false });
  delete json.skins;
  assert.equal(readMmdBones(json), null);
});

test('a bone of extras.mmd.bones that is no node gives no bones', () => {
  const json = model({ withBones: true });
  json.extras.mmd.bones[3].name = '無い';
  assert.equal(readMmdBones(json), null);
});

test('no extras.mmd gives no bones', () => {
  assert.equal(readMmdBones({ nodes: [], skins: [] }), null);
});

// --- real files ---
function readGlbJson(path) {
  const fd = openSync(path, 'r');
  try {
    const header = Buffer.alloc(20);
    readSync(fd, header, 0, 20, 0);
    assert.equal(header.toString('latin1', 0, 4), 'glTF', `${path}: GLB ではありません`);
    const json = Buffer.alloc(header.readUInt32LE(12));
    readSync(fd, json, 0, json.length, 20);
    return JSON.parse(json.toString('utf8'));
  } finally {
    closeSync(fd);
  }
}

for (const path of process.argv.slice(2)) {
  test(`real file: ${path}`, () => {
    const json = readGlbJson(path);
    const mmd = json.extras?.mmd;
    assert.ok(mmd, 'extras.mmd がありません');
    if (Array.isArray(mmd.bones)) {
      const withBones = readMmdBones(json);
      assert.ok(withBones, 'extras.mmd.bones から読めません');
      const { bones: _removed, ...rest } = mmd;
      const withoutBones = readMmdBones({ ...json, extras: { ...json.extras, mmd: rest } });
      assert.deepEqual(core(withoutBones), core(withBones));
      console.log(`  bones あり: ${withBones.length} ボーン、配列なしでも同じ結果`);
    } else {
      const bones = readMmdBones(json);
      assert.ok(bones, 'スキンからボーンを読めません');
      const maxBone = Math.max(...mmd.rigidBodies.map((rb) => rb.bone));
      assert.ok(bones.length > maxBone);
      console.log(`  bones なし: スキンから ${bones.length} ボーン (剛体の最大ボーン番号 ${maxBone})`);
    }
  });
}
