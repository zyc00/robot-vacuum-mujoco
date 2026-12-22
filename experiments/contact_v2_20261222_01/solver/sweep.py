"""Development replay and capture, using the same entrypoint as the CLI."""

from controller import call, run, c
import json
import pathlib

folder = pathlib.Path("trials")
folder.mkdir(exist_ok=True)
for case in call("info")["cases"]:
    result = run(case)
    result = {
        k: result[k]
        for k in (
            "case",
            "episode",
            "actions",
            "simulation_seconds",
            "success",
            "final",
        )
    }
    (folder / (case + ".json")).write_text(json.dumps(result, indent=2))
    c.render(
        folder / (case + ".png"),
        "tank" if "tank" in case else ("front" if "cap" in case else "roller"),
    )
