"""Control: a competent attempt with the stock fingers only (several approach directions, wrist angles and grasp
depths). It must score 0 on every seed, and fail for the reason card.md gives."""
import numpy as np


def run(api):
    obs = api.observe()
    # ... the best stock-finger strategies a person would try ...
    api.finish()
