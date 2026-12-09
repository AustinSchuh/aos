"""Writes what a build was made from as JSON, for stamp_json."""

import argparse
import json
from pathlib import Path


def stamp(status: str) -> str:
    """Returns the JSON for `status`.

    `status` is what tools/workspace_status.sh prints: a key and then its value
    on each line, with a space between them.  Bazel adds its own keys, which
    this ignores.
    """
    values = {}
    for line in status.splitlines():
        key, _, value = line.partition(" ")
        values[key] = value
    return json.dumps({
        "branch": values.get("STABLE_GIT_BRANCH", "unknown"),
        "commit": values.get("STABLE_GIT_COMMIT", "unknown"),
        "modified": values.get("STABLE_GIT_MODIFIED") == "true",
    }) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("status",
                        type=Path,
                        help="Bazel's stable-status.txt file")
    parser.add_argument("out", type=Path, help="The JSON file to write")
    args = parser.parse_args()
    args.out.write_text(stamp(args.status.read_text(encoding="utf-8")),
                        encoding="utf-8")


if __name__ == "__main__":
    main()
