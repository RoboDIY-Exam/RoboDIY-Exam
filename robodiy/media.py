"""`robodiy media upload`: put a task's media on RoboDIY Exam's public media dataset on Hugging Face, as a pull
request on the dataset; and the maintainers' upload of official runs to their private runs dataset.

The videos never go into git. A contributor runs `robodiy media upload tasks/<name>-standard` after
`robodiy record` and `robodiy eval` (with a Hugging Face account: `hf auth login`), and pastes the link
it prints into the GitHub pull request; the maintainers merge the dataset's pull request when they merge the task.

RoboDIY-Exam/RoboDIY-Exam-media (public):
  tasks/<name>/oracle.mp4, poster.jpg                 the reference solution on the public scene
  tasks/<name>/models/<config>-<mode>/replay.mp4, *.gz  the contributor's runs of the official models (`robodiy
                                                        eval`): the video, the agent's logs
RoboDIY-Exam/RoboDIY-Exam-runs (private until release):
  runs/<config>/<mode>/<name>/replay.mp4, episode.json   an official run (never the seed or hidden values)
"""
from pathlib import Path

DATASET = "RoboDIY-Exam/RoboDIY-Exam-media"
RUNS_DATASET = "RoboDIY-Exam/RoboDIY-Exam-runs"


def _api():
    try:
        from huggingface_hub import HfApi
    except ImportError:
        raise SystemExit("needs huggingface_hub: `pip install huggingface_hub`, then `hf auth login`")
    return HfApi()


def upload_task_media(task, dataset=DATASET):
    media = task.dir / "media"
    files = [media / "oracle.mp4", media / "poster.jpg"]
    missing = [f.name for f in files if not f.is_file()]
    if missing:
        raise SystemExit(f"media/{', media/'.join(missing)} missing: run `robodiy record tasks/{task.dir.name}` first")
    api = _api()
    runs = sorted(p.parent.name for p in media.glob("models/*/replay.mp4"))
    info = api.upload_folder(repo_id=dataset, repo_type="dataset", folder_path=str(media), path_in_repo=f"tasks/{task.base}",
                             allow_patterns=["oracle.mp4", "poster.jpg", "models/*/replay.mp4", "models/*/*.gz"], create_pr=True,
                             commit_message=f"{task.base}: reference video and poster"
                                            + (f", {len(runs)} runs of the official models" if runs else ""),
                             commit_description=f"Media of the task {task.base} (robodiy record, robodiy eval).")
    url = getattr(info, "pr_url", None) or str(info)
    num = getattr(info, "pr_num", None)
    try:  # a pull request made from code starts as a draft, which cannot be merged: publish it
        if num is not None:
            api.change_discussion_status(repo_id=dataset, repo_type="dataset", discussion_num=num, new_status="open")
    except Exception as e:
        print(f"could not publish the pull request ({type(e).__name__}): open it and press Publish")
    print(f"opened a pull request on the media dataset: {url}\npaste this link into your GitHub pull request")
    return url


def upload_run(trial_dir, model, mode, task_base, dataset=RUNS_DATASET):
    """An official run's video and verdict (maintainers, with write access to the dataset). episode.json holds the
    numbers, the stages done and how the episode ended, never the seed; result.json (every predicate's measured values)
    stays private."""
    v = Path(trial_dir) / "verifier"
    files = [f for f in ("replay.mp4", "episode.json") if (v / f).is_file()]
    api = _api()
    info = api.upload_folder(repo_id=dataset, repo_type="dataset", folder_path=str(v), allow_patterns=files,
                             path_in_repo=f"runs/{model}/{mode}/{task_base}",
                             commit_message=f"{task_base}: {model} ({mode})")
    print(f"uploaded {', '.join(files)} to runs/{model}/{mode}/{task_base} ({info})")
    return info
