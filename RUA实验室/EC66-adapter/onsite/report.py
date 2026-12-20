"""Write a compact evidence summary without retaining intermediate sessions."""
import json
from pathlib import Path
import tempfile
from preview import run, HERE

with tempfile.TemporaryDirectory() as temp:
    folder = Path(temp)/"episode"
    verdict = run(folder)
    obs = json.loads(next((folder/"observations").glob("*-0.json")).read_text(encoding="utf8"))
    rows = [json.loads(p.read_text(encoding="utf8")) for p in sorted(folder.glob("receipt*.json"))]
    summary = dict(provider="local-fixture", ora_commit="ccd1801", scene=obs["archive"],
                   steps=[dict(tool=r["tool"], sampled_states=r["samples"],
                               max_joint_delta_deg=round(r["max_joint_delta_deg"],3),
                               opening=r["after"]["opening"]) for r in rows], verdict=verdict)
    text = json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False)
    (HERE/"result.json").write_text(text,encoding="utf8")
    print(text)
