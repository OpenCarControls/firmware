"""Prints the workspace crates whose tests a change needs, on one line.

Reads the changed files on stdin, one path per line, from the repo's root:

    git diff --name-only main | python3 .github/ci/crates_to_test.py
"""

import json
import re
import subprocess
import sys
from pathlib import Path

# What every crate depends on, or what decides which tests run.
SHARED = re.compile(
    r"^(core-interface/|build-utils/|contracts$|Cargo\.(toml|lock)$"
    r"|\.github/(workflows/ci\.yml$|ci/))"
)
# Tested by the lint job, on every run.
TESTED_ELSEWHERE = {"xtask"}

changed = sys.stdin.read().splitlines()
metadata = json.loads(
    subprocess.check_output(
        ["cargo", "metadata", "--no-deps", "--format-version", "1"]
    )
)
root = Path(metadata["workspace_root"])
# Every member is listed, whichever manifest cargo is given: match them by directory.
crates = {
    package["name"]: Path(package["manifest_path"]).parent.relative_to(root).as_posix()
    for package in metadata["packages"]
    if package["name"] not in TESTED_ELSEWHERE
}
test_all = any(SHARED.match(path) for path in changed)
print(
    *sorted(
        name
        for name, directory in crates.items()
        if test_all or any(path.startswith(f"{directory}/") for path in changed)
    )
)
