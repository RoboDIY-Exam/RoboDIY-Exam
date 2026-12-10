"""Reference solution of <task>: a program run(api) that drives the robot of the episode through the same requests an
agent has (robot_client.py), in the privileged twin, so it may read the exact poses observe() reports. It must succeed
on the public scene and on the hidden one: find what is hidden (a force, a depth) by touch, with guarded moves and
measured contacts, never by assuming the public scene. api.caption(...) labels its steps in the reference video."""
import math
import numpy as np


def run(api):
    api.caption("Attempt 1 · stock fingers")
    obs = api.observe()
    # ... the stock attempt, then each printed tool: api.request_tool("D:<design name>") ...
    api.finish()
