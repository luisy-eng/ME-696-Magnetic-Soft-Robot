# Install ME696 website into your existing project

Your existing numerical simulator and actuation code are retained. This patch changes only website assets, front-end HTML, and the local Python server's routing; it does not edit numerical equations.

1. Stop the existing simulator in Terminal with `Ctrl+C`.
2. Open Terminal, then:

```bash
cd ~/Documents/Masters/ME-696-Magnetic-Soft-Robot
cp web3d/server.py web3d/server_before_website.py
unzip -o ~/Downloads/ME696_Project_Website_Addon.zip -d .
source .venv/bin/activate
python3 -m web3d.server
```

3. Visit **http://127.0.0.1:8765/** to see the project website. Visit **http://127.0.0.1:8765/simulator** for the full interactive simulator. You may need `Cmd+Shift+R` to refresh old assets.

**Before submitting:** replace `Add name before publishing` in `site/index.html`; add real experimental evidence once collected. Until deploying with a Python host, this remains a **local** website, not a public URL.

For hosting and experimental comparison information, see `README_WEBSITE.md`.
