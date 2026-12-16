// 立体表示 (WebXR).
//
// Works with anything that offers an "immersive-vr" session; checked on Meta Quest 3. A small
// glasses-free display such as Sony ELF-MN1 should work through its OpenXR runtime ("?xr=display"
// shows the model 10 cm tall at the origin), but that has not been tried on a real device.
//
// Nothing here touches the renderer until the button is pressed: people who never use it get
// exactly the flat-screen viewer.
//
// The model stays where it is; the camera is put in a rig that is moved, turned and scaled
// (xrPlacement.ts), so physics and motions run exactly as on the flat screen.
import * as THREE from 'three';
import type { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { anchorHeight, liftAfterZoom, placeRig, type Vec3, type XrMode } from './xrPlacement';

export interface XrHost {
  renderer: THREE.WebGLRenderer;
  scene: THREE.Scene;
  camera: () => THREE.PerspectiveCamera;
  controls: () => OrbitControls;
  model: () => THREE.Object3D | null;
  button: HTMLButtonElement;
  // Called just before the 立体表示 starts (the renderer must drive the frame loop from then on)
  // and after it has ended
  onChange: (presenting: boolean) => void;
}

export interface XrControl {
  presenting(): boolean;
  // Every frame while presenting: thumbsticks / keys turn and resize the model and raise the viewpoint
  update(delta: number): void;
}

// Clipping planes in real meters while presenting
const NEAR = 0.05;
const FAR = 200;
const TURN_SPEED = 1.5; // radians per second with the stick fully tilted
const ZOOM_SPEED = 1.0; // e-foldings per second
const LIFT_SPEED = 0.5; // meters per second (faster when the model is enlarged)
const MAX_LIFT = 30; // meters up or down
const DEAD_ZONE = 0.2;
const KEYS = ['ArrowLeft', 'ArrowRight', 'ArrowUp', 'ArrowDown', 'PageUp', 'PageDown'];

export function setupXr(host: XrHost, mode: XrMode): XrControl {
  const { renderer, button } = host;
  const xr = navigator.xr;
  const rig = new THREE.Group();
  const keys = new Set<string>();
  let session: XRSession | null = null;
  let starting = false;
  let floor = false;
  let yaw = 0;
  let zoom = 1;
  let lift = 0; // how far the viewpoint is raised, in real meters
  let placedModel: THREE.Object3D | null = null;
  let box: { min: Vec3; max: Vec3 } = { min: [0, 0, 0], max: [0, 0, 0] };
  // The flat-screen camera, restored at the end
  const saved = { position: new THREE.Vector3(), quaternion: new THREE.Quaternion(), near: 0, far: 0, fov: 0, zoom: 1 };

  xr?.isSessionSupported('immersive-vr').then(
    (supported) => document.body.classList.toggle('xr-available', supported),
    () => {}, // e.g. blocked by a permissions policy: the button stays hidden
  );

  button.addEventListener('click', () => {
    if (session) void session.end();
    else void start();
  });
  window.addEventListener('keydown', (e) => {
    if (!session || !KEYS.includes(e.key)) return;
    e.preventDefault();
    keys.add(e.key);
  });
  window.addEventListener('keyup', (e) => keys.delete(e.key));

  async function start() {
    if (!xr || starting || !host.model()) return;
    starting = true;
    try {
      const next = await xr.requestSession('immersive-vr', { optionalFeatures: ['local-floor'] });
      // A headset stands the model on the floor if the device knows where the floor is
      floor = mode === 'headset' && (await next.requestReferenceSpace('local-floor').then(() => true, () => false));
      renderer.xr.setReferenceSpaceType(floor ? 'local-floor' : 'local');

      const camera = host.camera();
      const controls = host.controls();
      saved.position.copy(camera.position);
      saved.quaternion.copy(camera.quaternion);
      saved.near = camera.near;
      saved.far = camera.far;
      saved.fov = camera.fov; // three.js overwrites these with the headset's while presenting
      saved.zoom = camera.zoom;
      // Seen from the same side as on the flat screen
      yaw = Math.atan2(camera.position.x - controls.target.x, camera.position.z - controls.target.z);
      zoom = 1;
      lift = 0;
      placedModel = null;

      host.scene.add(rig);
      rig.add(camera);
      camera.near = NEAR;
      camera.far = FAR;
      controls.enabled = false;
      next.addEventListener('end', end);
      session = next;
      place();
      renderer.xr.enabled = true;
      host.onChange(true);
      try {
        await renderer.xr.setSession(next);
      } catch (error) {
        await next.end();
        throw error;
      }
    } catch (error) {
      console.error('WebXR session failed to start', error);
    } finally {
      starting = false;
    }
  }

  function end() {
    if (!session) return;
    session = null;
    keys.clear();
    const camera = host.camera();
    rig.remove(camera);
    host.scene.remove(rig);
    camera.position.copy(saved.position);
    camera.quaternion.copy(saved.quaternion);
    camera.scale.set(1, 1, 1);
    camera.near = saved.near;
    camera.far = saved.far;
    camera.fov = saved.fov;
    camera.zoom = saved.zoom;
    camera.updateProjectionMatrix();
    host.controls().enabled = true;
    // After three.js's own 'end' handler, which gives the canvas its size back
    setTimeout(() => {
      renderer.xr.enabled = false;
      host.onChange(false);
    }, 0);
  }

  function place() {
    const model = host.model();
    if (model !== placedModel) {
      // A model opened while presenting is framed like the first one
      placedModel = model;
      const bounds = new THREE.Box3();
      if (model) bounds.setFromObject(model);
      if (bounds.isEmpty()) bounds.set(new THREE.Vector3(), new THREE.Vector3());
      box = { min: bounds.min.toArray(), max: bounds.max.toArray() };
    }
    const placement = placeRig(box, mode, yaw, zoom, floor, lift);
    rig.position.fromArray(placement.position);
    rig.rotation.set(0, placement.yaw, 0);
    rig.scale.setScalar(placement.scale);
    rig.updateMatrixWorld(true);
  }

  function update(delta: number) {
    if (!session) return;
    let turn = (keys.has('ArrowRight') ? 1 : 0) - (keys.has('ArrowLeft') ? 1 : 0);
    let grow = (keys.has('ArrowUp') ? 1 : 0) - (keys.has('ArrowDown') ? 1 : 0);
    let rise = (keys.has('PageUp') ? 1 : 0) - (keys.has('PageDown') ? 1 : 0);
    for (const source of session.inputSources) {
      const axes = source.gamepad?.axes;
      if (!axes) continue;
      // Thumbstick of an xr-standard controller (2, 3); a plain gamepad has it at (0, 1)
      const x = axes.length >= 4 ? axes[2] : axes[0] ?? 0;
      const y = axes.length >= 4 ? axes[3] : axes[1] ?? 0;
      if (Math.abs(x) > DEAD_ZONE) turn += x;
      if (Math.abs(y) <= DEAD_ZONE) continue;
      // Pushing a stick forward gives a negative value. The left stick raises the viewpoint,
      // the right one (or a controller that is neither) resizes the model.
      if (source.handedness === 'left') rise -= y;
      else grow -= y;
    }
    // Tilting right turns the model counter-clockwise seen from above (the viewer goes the other way)
    yaw -= turn * TURN_SPEED * delta;
    const zoomed = THREE.MathUtils.clamp(zoom * Math.exp(grow * ZOOM_SPEED * delta), 0.1, 10);
    if (zoomed !== zoom) {
      // Resize around what is in front of the eyes, so that the view does not slide up or down.
      // The camera's own position is the head in the device's space (three.js sets it each frame).
      const eye = mode === 'display' ? 0 : host.camera().position.y - anchorHeight(mode, floor);
      lift = liftAfterZoom(lift, eye, zoomed / zoom);
      zoom = zoomed;
    }
    lift = THREE.MathUtils.clamp(lift + rise * LIFT_SPEED * Math.max(1, zoom) * delta, -MAX_LIFT, MAX_LIFT);
    place();
  }

  return { presenting: () => session !== null, update };
}
