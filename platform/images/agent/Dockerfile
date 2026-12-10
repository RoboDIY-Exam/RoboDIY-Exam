# robodiy-agent: the agent's container of every task. It has no simulator, no scene and no tests: only the agent kit
# (./robot and robot_client.py, the client of the episode's robot service; run_program.py; ./print_check.sh with the
# same printer as the tool station; printer.md), Python with numpy, scipy, OpenCV and Pillow for the camera and depth
# images, and the pinned agent CLIs, so Harbor runs them without installing anything at run time.
#   docker build -f platform/images/agent/Dockerfile -t robodiy-agent:$(cat platform/VERSION) platform
FROM docker.io/library/ubuntu:24.04@sha256:168a88cc61bdd95c8f871e3903d4e0a525e340c2b28a70dadd6d1503ecc7c391

ARG NODE_VERSION=22.12.0
ARG CODEX_VERSION=0.174.0
ARG CLAUDE_CODE_VERSION=2.1.337
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3 python3-venv python3-numpy python3-scipy python3-opencv python3-pil python3.12-venv ripgrep tmux curl ca-certificates git less jq xz-utils \
      fonts-dejavu-core procps \
    && rm -rf /var/lib/apt/lists/*
# Node.js from nodejs.org (the agent CLIs need Node >= 22; Ubuntu 24.04 ships 18), checked against its SHASUMS256.txt
RUN cd /tmp && curl -fsSLO https://nodejs.org/dist/v${NODE_VERSION}/node-v${NODE_VERSION}-linux-x64.tar.xz \
    && curl -fsSL https://nodejs.org/dist/v${NODE_VERSION}/SHASUMS256.txt | grep " node-v${NODE_VERSION}-linux-x64.tar.xz$" | sha256sum -c - \
    && tar -xJf node-v${NODE_VERSION}-linux-x64.tar.xz -C /usr/local --strip-components=1 --exclude CHANGELOG.md --exclude LICENSE --exclude README.md \
    && rm node-v${NODE_VERSION}-linux-x64.tar.xz && node --version
RUN npm install -g --no-fund --no-audit @openai/codex@${CODEX_VERSION} @anthropic-ai/claude-code@${CLAUDE_CODE_VERSION} \
    && codex --version && claude --version

COPY printer/requirements.txt /opt/robodiy/printer/requirements.txt
RUN /usr/bin/python3.12 -m venv /opt/robodiy/printer-venv \
    && /opt/robodiy/printer-venv/bin/pip install --no-cache-dir -q -r /opt/robodiy/printer/requirements.txt
COPY printer/printer.py /opt/robodiy/printer/printer.py
COPY kit/ /opt/robodiy/kit/
COPY VERSION /opt/robodiy/VERSION
RUN chmod +x /opt/robodiy/kit/*.sh && chmod -R a+rX /opt/robodiy
ENV ROBODIY_PRINTER_PY=/opt/robodiy/printer-venv/bin/python ROBODIY_PRINTER=/opt/robodiy/printer/printer.py
WORKDIR /app/output
