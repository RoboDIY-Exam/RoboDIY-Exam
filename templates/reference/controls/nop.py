"""Control: does nothing (observe, then finish). Must score 0 on every seed."""


def run(api):
    obs = api.observe()
    api.finish()
