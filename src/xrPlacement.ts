// Where the viewer stands in the scene during 立体表示 (WebXR, see xr.ts).
//
// The model is never moved or scaled (its physics runs in scene units). Instead the camera sits
// in a "rig" whose matrix is T(position) · Ry(yaw) · S(scale): one real meter is `scale` scene
// units, so a 20-unit PMX model seen with scale 20 looks 1 m tall.

export type XrMode = 'headset' | 'display';
export type Vec3 = [number, number, number];

export interface RigPlacement {
  position: Vec3;
  yaw: number;
  scale: number;
}

// How big the model looks and where it is in the real world (meters)
const HEADSET_HEIGHT = 1.0;
const HEADSET_DISTANCE = 1.2;
const ASSUMED_EYE_HEIGHT = 1.0; // when the device gives no floor: the origin is at the eyes
const DISPLAY_HEIGHT = 0.1; // small glasses-free displays such as ELF-MN1 (not verified)

// A headset unless the URL says "?xr=display" (a small 3D display)
export function xrModeFromUrl(search: string): XrMode {
  return new URLSearchParams(search).get('xr') === 'display' ? 'display' : 'headset';
}

// The real height (meters, in the device's space) of the point the model is resized around when
// the viewpoint is not raised: its feet for a headset, its center on a small display
export function anchorHeight(mode: XrMode, floor: boolean) {
  return mode === 'display' || floor ? 0 : -ASSUMED_EYE_HEIGHT;
}

// Resizing by `factor` scales everything from the anchor, so the part of the model in front of
// the eyes would slide up or down. This is the lift that keeps it in place. eyeAboveAnchor: the
// viewer's eye height minus anchorHeight() (0 on a small display, which resizes around its center).
export function liftAfterZoom(lift: number, eyeAboveAnchor: number, factor: number) {
  return (eyeAboveAnchor + lift) * factor - eyeAboveAnchor;
}

// box: the model's bounding box in the scene. yaw: the direction the viewer sees the model from
// (0 = from +Z). zoom: 1 = the size above, 2 = twice as big. floor: the real origin is on the
// floor (otherwise at the eyes). lift: how far the viewpoint is raised, in real meters (the model
// appears that much lower).
export function placeRig(
  box: { min: Vec3; max: Vec3 },
  mode: XrMode,
  yaw: number,
  zoom: number,
  floor: boolean,
  lift = 0,
): RigPlacement {
  const size = box.max.map((v, i) => v - box.min[i]);
  const center = box.min.map((v, i) => (v + box.max[i]) / 2);
  const height = size[1] || Math.max(size[0], size[2]) || 1;
  const scale = height / ((mode === 'display' ? DISPLAY_HEIGHT : HEADSET_HEIGHT) * zoom);

  // The scene point `anchor` appears at the real point `real`
  const anchor: Vec3 = mode === 'display' ? [center[0], center[1], center[2]] : [center[0], box.min[1], center[2]];
  const real: Vec3 = [0, anchorHeight(mode, floor), mode === 'display' ? 0 : -HEADSET_DISTANCE];

  // position = anchor - Ry(yaw) · (scale · real)
  const x = real[0] * scale;
  const y = (real[1] - lift) * scale;
  const z = real[2] * scale;
  const cos = Math.cos(yaw);
  const sin = Math.sin(yaw);
  return {
    position: [anchor[0] - (x * cos + z * sin), anchor[1] - y, anchor[2] - (-x * sin + z * cos)],
    yaw,
    scale,
  };
}
