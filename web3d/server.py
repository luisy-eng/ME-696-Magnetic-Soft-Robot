import argparse
import os
from web_server import Handler, sim

class ProductionHandler(Handler):
    def do_GET(self):
        if self.path == "/api/health":
            return self.reply({
                "status": "ok",
                "project": "ME696",
                "version": "3.1"
            })
        return super().do_GET()

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()

    port = int(os.environ.get("PORT", "8765"))

    print(
        f"ME696 website: http://{args.host}:{port}",
        flush=True
    )

    sim.ThreadingHTTPServer(
        (args.host, port),
        ProductionHandler
    ).serve_forever()
