# KOMOREBI — Modding Project Structure

Unpacked from the single-file HTML bundle into a standard Vite web project.

## Project Layout

- `index.html` — Entry HTML shell (`<canvas id="view">` + `<div id="ui">`)
- `src/styles.css` — Page & overlay styles
- `src/game.js` — Beautified game + Three.js WebGL 2 engine (`58,026` lines)
- `public/world.bin` — Decompressed binary terrain & scatter dataset (`6.41 MB`), fetched at `/world.bin`
- `package.json` — Vite dev/build setup

## Running Locally

```bash
npm run dev
```

Build for production:

```bash
npm run build
```

## Key Modding Entry Points

### 1. Live Runtime Globals (DevTools Console)
At startup (`CI()` in `src/game.js` around line `57986`), the game exposes live handles on `window`:
- `window.__game` — Main game controller (`play()`, `setConditions()`, `applyGarage()`, `state`, `frame()`)
- `window.__car` — Player car object (`root`, physics/visuals)
- `window.__world` — Loaded world (`layout`, `roads`, `routes`, `lanterns`, `medals`)
- `window.__engine` — WebGL 2 / Three.js renderer wrapper
- `window.__fx` — Effects system

### 2. Code Locations in `src/game.js`
- **World binary loader (`d6()`):** `src/game.js:54830` — Loads `/world.bin` and reconstructs `terrain.height`.
- **GPU quality auto-detection (`Tx()`):** `src/game.js:57891` — Maps `WEBGL_debug_renderer_info` GPU names to `low` / `medium` / `ultra`.
- **Main boot sequence (`CI()`):** `src/game.js:57919` — Initializes WebGL 2, world, car, audio, FX, UI, and game loop.
- **Route descriptions (`zI`):** `src/game.js:58008` — Text for `waldrunde`, `schreinpfad`, and `bergkamm`.
