# ME 696 — Step 4A modern light/dark interface patch (v0.3)

This patch changes **only `web3d/index.html`**, starting from the WebGL-fallback version. It leaves the Python Step 2F solver, equations, controls, data output, and Arduino firmware unchanged.

## Install (macOS)

1. Stop the running simulator in Terminal with **Control+C**.
2. Download and extract `ME696_Step4A_Modern_UI_Patch.zip` into the repository root:

```bash
cd ~/Documents/Masters/ME-696-Magnetic-Soft-Robot
unzip -o ~/Downloads/ME696_Step4A_Modern_UI_Patch.zip -d .
python3 -m web3d.server
```

3. Open `http://127.0.0.1:8765` and hard-refresh with **Cmd+Shift+R**.

## What's improved

- **Light mode by default** with soft gray background, white cards, quiet blue accent.
- **Night mode** toggle in top-right; saves choice locally in your browser.
- Theme-aware 2D/3D viewport and response graphs (not just recolored page chrome).
- Cleaner title, sentence-case section headings, quieter cards and labels, consistent slider buttons, improved mobile layout.
- Existing **2D fallback** remains available if WebGL is blocked.
- Existing model caveats remain prominently labeled; obstacle is still geometry-only.

## Checks

If the UI doesn't change, verify that the ZIP was extracted **at the repository root** so `web3d/index.html` is replaced. Stop/restart server and hard-refresh in the browser.

CSS theme colors can be edited near the top of `web3d/index.html`. Theme selection uses browser `localStorage` key `me696-theme` (default light on first visit).
