# robodiy-isaac51: the simulator image. Every task's robot service (the `sim` sidecar) is built FROM it.
# Isaac Sim 5.1.0 comes from the BEHAVIOR-1K 3.9.2 image (its `behavior` conda env: isaacsim 5.1.0.0, Python 3.11),
# pinned by digest. Building it accepts the NVIDIA Isaac Sim / Omniverse licence of that base image, so the image is
# built locally by each user and never published.
#   docker build -f platform/images/isaac51/Dockerfile -t robodiy-isaac51:$(cat platform/VERSION) platform
FROM docker.io/stanfordvl/behavior:3.9.2@sha256:2702900192741904e69a573aa7869ea51c592586f9791050796efc37faa893fb

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends python3.12 python3.12-venv fonts-dejavu-core util-linux \
    && rm -rf /var/lib/apt/lists/* \
    && (id -u robodiy >/dev/null 2>&1 || useradd -m -u 1001 -s /bin/bash robodiy)

# The 3D printer, in its own pinned venv (the agent image has the same one, so ./print_check.sh agrees with the station).
COPY printer/requirements.txt /opt/robodiy/printer/requirements.txt
RUN /usr/bin/python3.12 -m venv /opt/robodiy/printer-venv \
    && /opt/robodiy/printer-venv/bin/pip install --no-cache-dir -q -r /opt/robodiy/printer/requirements.txt
# Third-party assets: RoboDojo Franka (Apache-2.0), CC0 textures, a mirror of the NVIDIA content in nvidia_assets.txt
# (fetched with the printer venv's Python, whose usd-core reads the USD files to find what they reference).
COPY assets/fetch_assets.py assets/nvidia_assets.txt /opt/robodiy/assets-src/
RUN /opt/robodiy/printer-venv/bin/python -I /opt/robodiy/assets-src/fetch_assets.py /opt/robodiy/assets

COPY printer/printer.py /opt/robodiy/printer/printer.py

COPY sim/ /opt/robodiy/sim/
COPY runtime/ /opt/robodiy/runtime/
COPY VERSION /opt/robodiy/VERSION
ENV ROBODIY_ASSETS=/opt/robodiy/assets \
    ROBODIY_NVIDIA_ROOT=/opt/robodiy/assets/nvidia \
    ROBODIY_GENERATED=/opt/robodiy/assets/generated \
    ROBODIY_TEXTURES=/opt/robodiy/assets/textures \
    ROBODOJO_ASSETS_DIR=/opt/robodiy/assets/robodojo/Assets \
    ROBODIY_PRINTER_PY=/opt/robodiy/printer-venv/bin/python \
    ROBODIY_PRINTER=/opt/robodiy/printer/printer.py \
    ROBODIY_DATA=/var/robodiy/data \
    ROBODIY_CACHE=/cache/isaac \
    NVIDIA_DRIVER_CAPABILITIES=all \
    PYTHONPATH=/opt/robodiy/sim
# Kit writes its caches, data and logs inside the isaacsim package; they are links into the /cache volume, so the
# unprivileged episode user can write them and shader caches survive between episodes.
RUN /opt/conda/envs/behavior/bin/python /opt/robodiy/sim/robodiy_sim/backdrop_textures.py /opt/robodiy/assets/generated \
    && chmod +x /opt/robodiy/runtime/*.sh \
    && (id -u robodiy-print >/dev/null 2>&1 || useradd -M -u 1002 -s /usr/sbin/nologin robodiy-print) \
    && K=/opt/conda/envs/behavior/lib/python3.11/site-packages/isaacsim/kit \
    && for d in cache data logs; do rm -rf $K/$d && ln -s /cache/isaac/kit/$d $K/$d; done \
    && command -v pkill >/dev/null && command -v setpriv >/dev/null \
    && mkdir -p /var/robodiy/data /cache/isaac && chown -R robodiy:robodiy /var/robodiy/data /cache \
    && chmod -R a+rX /opt/robodiy
