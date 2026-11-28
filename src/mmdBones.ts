// The PMX bones of a glTF file converted from PMX by mmd2gltf / mmd2gltf-cs: which glTF node is
// which PMX bone. The rigid bodies in extras.mmd refer to their bone by PMX bone index.
//
// Files converted since 2026-08-17 list the bones in extras.mmd.bones (PMX order). Older files
// have no such list; there the converter wrote the bones as the skin's joints in PMX order, with
// the PMX parent as the glTF parent, so the same information is read from the skin.
//
// No three.js here: this only reads the glTF JSON (see tools/test/mmdBones.test.mjs).

// extras.mmd is plain JSON written by the converter
// eslint-disable-next-line @typescript-eslint/no-explicit-any
type Json = any;

export interface MmdBone {
  name: string;
  /** PMX index of the parent bone, -1 for none. */
  parent: number;
  deformLayer: number;
  /** glTF node index of the bone. */
  node: number;
}

const num = (v: Json) => (typeof v === 'number' && Number.isFinite(v) ? v : 0);
const index = (v: Json) => (Number.isInteger(v) ? (v as number) : -1);

/** The bones in PMX order, or null when the file does not tell (then there is no physics). */
export function readMmdBones(json: Json): MmdBone[] | null {
  const mmd = json?.extras?.mmd;
  if (!mmd) return null;
  return Array.isArray(mmd.bones) ? bonesFromList(json, mmd.bones) : bonesFromSkin(json, mmd);
}

function bonesFromList(json: Json, mmdBones: Json[]): MmdBone[] | null {
  // PMX bone → glTF node, by name. The skin's joints come first: other nodes (the mesh, the
  // skeleton root) can share a name with a bone.
  const nodeOfName = new Map<string, number>();
  for (const skin of json.skins ?? []) {
    for (const node of skin.joints ?? []) {
      const name = json.nodes?.[node]?.name;
      if (typeof name === 'string' && !nodeOfName.has(name)) nodeOfName.set(name, node);
    }
  }
  (json.nodes ?? []).forEach((node: Json, i: number) => {
    if (typeof node?.name === 'string' && !nodeOfName.has(node.name)) nodeOfName.set(node.name, i);
  });

  const bones: MmdBone[] = [];
  for (const b of mmdBones) {
    const node = nodeOfName.get(b?.name);
    if (node === undefined) return null;
    bones.push({ name: String(b.name), parent: index(b.parent), deformLayer: num(b.deformLayer), node });
  }
  return bones.length > 0 ? bones : null;
}

function bonesFromSkin(json: Json, mmd: Json): MmdBone[] | null {
  const nodes: Json[] = Array.isArray(json.nodes) ? json.nodes : [];
  const joints: Json[] = json.skins?.[0]?.joints;
  if (!Array.isArray(joints) || joints.length === 0) return null;
  if (!joints.every((node) => Number.isInteger(node) && nodes[node])) return null;

  // Every rigid body must name one of these bones, otherwise this is not the PMX bone list
  const rigidBodies: Json[] = Array.isArray(mmd.rigidBodies) ? mmd.rigidBodies : [];
  if (rigidBodies.some((rb) => index(rb?.bone) >= joints.length)) return null;

  const boneOfNode = new Map<number, number>();
  joints.forEach((node, i) => {
    if (!boneOfNode.has(node)) boneOfNode.set(node, i);
  });
  if (boneOfNode.size !== joints.length) return null; // a node listed twice

  const parentOfNode = new Map<number, number>();
  nodes.forEach((node, i) => {
    for (const child of node?.children ?? []) parentOfNode.set(child, i);
  });

  return joints.map((node) => {
    const parent = parentOfNode.get(node);
    return {
      name: String(nodes[node].name ?? ''),
      parent: parent !== undefined ? (boneOfNode.get(parent) ?? -1) : -1,
      deformLayer: num(nodes[node].extras?.mmd?.layer),
      node,
    };
  });
}
