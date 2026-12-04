"""Re-run one original five-seed acceptance baseline against its stored hashes."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
import run


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repository", type=Path)
    parser.add_argument("revision", choices=["539e776", "b6bf4bd"])
    parser.add_argument("firmware", choices=["mygo", "reference"])
    args = parser.parse_args()
    run.ROOT = args.repository.resolve()
    compare = run.check_results

    def capture(baseline, results, entries, batch, exact):
        compare(baseline, results, entries, batch, exact)
        details = []
        for result, entry in zip(results, entries, strict=True):
            trace = json.loads((batch / Path(entry["id"]).name / "telemetry.json").read_bytes())
            details.append(dict(seed=result['seed'], trajectory_sha256=run.trajectory_hash(trace['frames']),
                                frames_sha256=entry['frames_sha256']))
        path = HERE / f'baseline-{args.revision}-{args.firmware}.json'
        summary = dict(archive=baseline['archive'], project=args.firmware, pillow=run.pillow_version,
                  model_sha256=hashlib.sha256(run.MODEL.read_bytes()).hexdigest(),
                  exact_match=True, seeds=details)
        path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf8", newline="\n")
    run.check_results = capture
    sys.argv = ["run.py", "--revision", args.revision, "--firmware", args.firmware, "--check", "--exact"]
    run.main()


if __name__ == "__main__":
    main()
