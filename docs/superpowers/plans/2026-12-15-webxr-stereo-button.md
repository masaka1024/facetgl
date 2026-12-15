# WebXR 立体表示ボタン Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `?xr` 付きの Web 版で、開いたモデルを WebXR (`immersive-vr`) で立体表示するボタンを追加する。

**Architecture:** XR の処理は `src/xr.ts` (セッション管理) と `src/xrPlacement.ts` (置き場所の計算、純粋関数) に置く。モデルは動かさず、カメラを載せたリグ (Group) の位置・向き・縮尺で見る側を動かす。`main.ts` は `?xr` のときだけ XR を組み込み、それ以外は従来の経路をそのまま通る。

**Tech Stack:** three.js 0.160 (`renderer.xr`), TypeScript, Vite, node:test + esbuild。

**Spec:** `docs/superpowers/specs/2026-12-15-webxr-stereo-button-design.md`

## Global Constraints

- `?xr` がないときの動作を変えない。描画ループは `requestAnimationFrame` のまま。
- 依存パッケージを追加しない (エミュレーターは検証時に作業用フォルダーへ入れる)。
- モデル、物理、モーションのコードに触れない。
- Tauri ではボタンを出さない。

## Review Focus

- モデルの高さが 0 (平面) や空のとき: 縮尺が 0 や無限大にならない。→ Task 1 のテスト。
- 立体表示中に別のモデルを開く: 新しいモデルに合わせて置き直す。→ Task 2 (`update` がモデルの入れ替わりを検出)。
- 平行投影のまま開始: 透視カメラで描画し、終了後は平行投影の画面に戻る。→ Task 3 で確認。
- `local-floor` が使えない機器: `local` に切り替え、目の高さを 1 m と仮定する。→ Task 1 のテスト。
- 立体表示中のウィンドウのリサイズ: レンダラーのサイズを変えない。→ Task 2。

---

### Task 1: 置き場所の計算

**Files:** Create `src/xrPlacement.ts`, `tools/test/xrPlacement.test.mjs`; Modify `package.json` (`test` で両方のテストを実行)

**Interfaces (Produces):**
```ts
export type XrMode = 'headset' | 'display';
export type Vec3 = [number, number, number];
export interface RigPlacement { position: Vec3; yaw: number; scale: number }
// '?xr' → 'headset', '?xr=display' → 'display', それ以外 → null
export function xrModeFromUrl(search: string): XrMode | null;
// リグの行列 = T(position)·Ry(yaw)·S(scale)。実空間 1 m がシーンの scale 単位になる
export function placeRig(box: { min: Vec3; max: Vec3 }, mode: XrMode, yaw: number, zoom: number, floor: boolean): RigPlacement;
```
値: headset は高さ 1.0 m、足元 (箱の中心 x,z と min.y) を実空間 (0, 0, -1.2) に。`floor` が false なら (0, -1.0, -1.2)。display は高さ 0.10 m、箱の中心を実空間の原点に。高さ 0 のときは最大辺、それも 0 なら 1 を使う。`scale = 高さ / (目標の高さ × zoom)`。

- [ ] テストを書く: URL の 3 通り / 高さ 20 の箱で headset・yaw 0 → scale 20, position (cx, min.y, cz + 24) / yaw π/2 → (cx + 24, min.y, cz) / zoom 2 → scale 10 / display → scale 200, position = 中心 / floor なし → position.y = min.y + 20 / 高さ 0 の箱 → scale が有限で正
- [ ] 失敗を確認 → 実装 → `npm test` が通る → コミット

### Task 2: セッション管理と本体への組み込み

**Files:** Create `src/xr.ts`; Modify `src/main.ts`, `index.html`, `src/i18n.ts`

**Interfaces (Produces):**
```ts
export interface XrHost {
  renderer: THREE.WebGLRenderer; scene: THREE.Scene;
  camera: () => THREE.PerspectiveCamera; controls: () => OrbitControls;
  model: () => THREE.Object3D | null; button: HTMLButtonElement;
  onChange: (presenting: boolean) => void;
}
export interface XrControl { presenting(): boolean; update(delta: number): void }
export function setupXr(host: XrHost, mode: XrMode): XrControl;
```
- `setupXr`: `renderer.xr.enabled = true`。`immersive-vr` が使えれば `body` に `xr-available` を付ける。ボタンで開始/終了。
- 開始: カメラの位置・向き・near・far を保存し、リグに載せ、near 0.05 / far 200 にする。yaw の初期値は今のカメラの方位。基準空間は headset なら `local-floor` (不可なら `local`)、display なら `local`。
- `update`: スティック (axes[2], axes[3]、なければ [0], [1]、不感帯 0.2) と矢印キーで yaw と zoom (0.1〜10) を変え、`placeRig` の結果をリグに反映。モデルが入れ替わったら箱を取り直す。
- 終了: カメラを元に戻し、`onChange(false)`。
- `main.ts`: `?xr` かつ Tauri でないときだけ `setupXr`。`animate` は XR なしなら従来どおり `requestAnimationFrame`、ありなら `setAnimationLoop`。表示中は `controls.update()` の代わりに `xr.update(delta)`、カメラは透視、リサイズは無視。
- `index.html`: `#xr-button` (`body.loaded.xr-available` のとき表示、表示中は `active`)。`i18n.ts`: `xr.enter` 立体表示 / `xr.exit` 立体表示を終了 / `xr.title`。

- [ ] 実装 → `npm run build` と `npm test` が通る → コミット

### Task 3: 検証

- [ ] `?xr` なしで変更前後のスクリーンショットが一致し、ボタンが出ない
- [ ] IWER エミュレーター (Quest 3) で: ボタンが出る → 開始 → 左右の目に描画される → スティックで回転・拡大 → 終了でカメラが戻る。MMD 表示 (輪郭線) と平行投影でも確認
- [ ] 見つかった問題を直してコミット、プッシュ
