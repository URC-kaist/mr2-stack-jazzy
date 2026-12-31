"""Run Lite with the normal dashboard, virtual XBee, controllers and H.264 path."""
import json
from pathlib import Path
import signal
import subprocess
import sys
import tempfile

import yaml
from mr2_simulation.training import description
from cameras import CONFIG, camera_config
from lite_cli import parse_args
from training_stack import HERE, controls, start_encoder, supervise, wait_for_feedback


def run(options):
    if options.mode == "vcan":
        subprocess.run(["bash", HERE / "../../scripts/vcan0.bash", "vcan83"], check=True)
    model = description("direct", arm=options.arm, year=options.year)
    video = camera_config(yaml.safe_load(CONFIG.read_text()), options.cameras, options.arm)
    with tempfile.TemporaryDirectory(prefix="mr2-training-") as folder:
        stats = Path(folder) / "stats.json"
        config = None
        if video["streams"]:
            config = Path(folder) / "cameras.json"
            config.write_text(json.dumps(video))
        with controls(options.mode, config, arm=options.arm, model=model,
                      lite_stats=stats, year=options.year) as session:
            if config:
                start_encoder(session, config)
            args = [sys.executable, "-u", HERE / "lite_engine.py", options.mode,
                    "--year", options.year, "--arm", options.arm, "--cameras", options.cameras,
                    "--stats", stats]
            if options.gui:
                args.append("--gui")
            engine = session.start("lite", args)
            print(f"Starting Lite {options.mode} ... see state/lite.log", flush=True)
            wait_for_feedback(session, options.arm)
            supervise(session, engine, options.no_browser)


if __name__ == "__main__":
    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    try:
        run(parse_args())
    except KeyboardInterrupt:
        pass
