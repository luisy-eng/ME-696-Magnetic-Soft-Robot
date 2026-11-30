# ME 696 — v0.4 Calm Controls Sidebar

**UI-only update** for the existing Step 4A web simulator. The Python solver, parameter bounds, data output, playback, 2D fallback, 3D, CSV, and light/night themes are unchanged.

## Install on Mac
1. Stop the local server (`Ctrl+C` in Terminal).
2. In a terminal, run:

```bash
cd ~/Documents/Masters/ME-696-Magnetic-Soft-Robot
unzip -o ~/Downloads/ME696_Step4A_Controls_v04_Patch.zip -d .
python3 -m web3d.server
```

3. Open http://127.0.0.1:8765 and hard-refresh (`Cmd+Shift+R`).

## UI features
- **Hide controls** in the top bar: the viewport expands and a floating **Show controls** pill appears.
- **Basic**: preset, distance, magnet rotation, duration, obstacle height and visibility.
- **Advanced**: collapsible Material assumptions and Display options sections.
- **Current inputs** summary and a "Changes pending" status make it clear that sliders require **Run simulation** to recompute.
- The selected night/day theme, last sidebar visibility, and last Basic/Advanced tab are remembered in this browser.
- Small screens use a slide-over drawer with backdrop, close button, and Escape dismissal.
- Hidden inputs are never reset. A plot resize is requested when the sidebar opens/closes.

## Verification
The HTML can be used without an external stylesheet or JS module. No changes to the backend numerical model are included in this patch. 

## Important physics limitation
This remains an uncalibrated planar numerical model. Obstacle geometry is a reference display only; physical collision/traversal is not implemented.
