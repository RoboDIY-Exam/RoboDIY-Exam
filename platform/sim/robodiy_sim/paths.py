"""Where the simulator library finds things. Every location comes from an environment variable; the platform image
sets them all, so task code never needs a path of its own."""
import os
from pathlib import Path

DATA = Path((os.environ.get("ROBODIY_DATA") or "/var/robodiy/data"))  # caches and generated files (writable)
ASSETS = Path((os.environ.get("ROBODIY_ASSETS") or "/opt/robodiy/assets"))  # third-party assets (read-only)
ROBODOJO = Path((os.environ.get("ROBODOJO_ASSETS_DIR") or str(ASSETS / "robodojo/Assets")))  # Franka USD, materials (Apache-2.0)
TEXTURES = (os.environ.get("ROBODIY_TEXTURES") or str(ASSETS / "textures"))  # CC0 Poly Haven / ambientCG textures
GENERATED = (os.environ.get("ROBODIY_GENERATED") or str(DATA / "generated"))  # procedural backdrop images (backdrop_textures.py)
# NVIDIA's public Isaac Sim content. Inside the platform image this is a local mirror, so no run needs the network.
NVIDIA = (os.environ.get("ROBODIY_NVIDIA_ROOT") or "https://omniverse-content-production.s3-us-west-2.amazonaws.com")  
CACHE = Path((os.environ.get("ROBODIY_CACHE") or str(DATA / "cache")))  # Kit and shader caches
PRINTER_PY = (os.environ.get("ROBODIY_PRINTER_PY") or "/opt/robodiy/printer-venv/bin/python")  
PRINTER = (os.environ.get("ROBODIY_PRINTER") or "/opt/robodiy/printer/printer.py")  