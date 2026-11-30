# ME 696 Step 4A — WebGL troubleshooting + 2D fallback patch

The original **Step 4A 3D viewport is built with Plotly mesh3d/scatter3d**, which requires browser WebGL. If WebGL is disabled (commonly by Chrome graphics acceleration or GPU restrictions), Plotly displays the large WebGL error message even while the Python solver and numerical KPIs work normally.

## Install into existing project on Mac

1. **Stop the running server** in Terminal using `Ctrl+C`.
2. From your repository root, extract `ME696_Step4A_WebGL_Fix.zip` (it replaces ONLY `web3d/index.html` and adds this note):

```bash
cd ~/Documents/Masters/ME-696-Magnetic-Soft-Robot
unzip -o ~/Downloads/ME696_Step4A_WebGL_Fix.zip -d .
python3 -m web3d.server
```

3. Open `http://127.0.0.1:8765` in browser and use `Cmd+Shift+R` to refresh the changed page.
4. In the visualization, click **2D · no WebGL** for a working side-view scientific simulation. It uses exactly the same Step 2F numerical frames, with play/slider and view controls. If WebGL is available, **3D · WebGL** remains selectable.

## Browser fix for genuine 3D

- **Chrome**: open `chrome://settings/system` and enable **Use graphics acceleration when available**, then Relaunch Chrome.
- Open `chrome://gpu` and inspect WebGL status (hardware accelerated or disabled).
- Test `https://get.webgl.org/` (should show a rotating cube).
- Alternatively try Safari or Firefox. Some Chrome/macOS combinations have GPU-driver or GPU-blocklist issues.

Do not force-enable blocked GPU drivers through unsafe flags just to run this research visualization. The 2D fallback avoids that risk.

## Scope

The 2D mode shows the **actual planar (x–z) numerical beam**, field direction indicators and projected 20 mm cube magnet; obstacle geometry is shown but still **not collision-solved**. Motion predictions are uncalibrated and not experimental validation.

The patch does not alter the numerical solver, simulation equations, data, or Arduino code.
