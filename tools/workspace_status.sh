#!/bin/bash

# Prints the git branch and commit, and whether the tracked files differ from
# that commit.  stamp_json, in //tools/build_rules:stamp.bzl, puts them in a
# file.
#
# Bazel runs this from the workspace root before each build.  See
# --workspace_status_command in .bazelrc.  When a key that starts with STABLE_
# changes, Bazel rebuilds everything that reads it.

set -u

if ! commit="$(git rev-parse HEAD 2>/dev/null)"; then
  echo "STABLE_GIT_BRANCH unknown"
  echo "STABLE_GIT_COMMIT unknown"
  echo "STABLE_GIT_MODIFIED false"
  exit 0
fi

# This is "HEAD" when no branch is checked out.
branch="$(git rev-parse --abbrev-ref HEAD 2>/dev/null || echo unknown)"

# Ignore untracked files, because a checkout collects them.  --no-optional-locks
# keeps this from locking the index, which could get in the way of another git
# command.
if [[ -n "$(git --no-optional-locks status --porcelain --untracked-files=no 2>/dev/null)" ]]; then
  modified=true
else
  modified=false
fi

echo "STABLE_GIT_BRANCH ${branch}"
echo "STABLE_GIT_COMMIT ${commit}"
echo "STABLE_GIT_MODIFIED ${modified}"
