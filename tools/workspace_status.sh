#!/bin/bash

# What a build was made from, for the rules that stamp it in (stamp_json in
# //tools/build_rules:stamp.bzl): the git branch and commit, and whether the
# tracked files differ from that commit.  Bazel runs this from the workspace
# root before each build; see --workspace_status_command in .bazelrc.  Keys
# starting STABLE_ rebuild what reads them when they change.

set -u

if ! commit="$(git rev-parse HEAD 2>/dev/null)"; then
  echo "STABLE_GIT_BRANCH unknown"
  echo "STABLE_GIT_COMMIT unknown"
  echo "STABLE_GIT_MODIFIED false"
  exit 0
fi

# HEAD when detached.
branch="$(git rev-parse --abbrev-ref HEAD 2>/dev/null || echo unknown)"

# Untracked files don't count: a checkout gathers them.  No optional locks, so
# this never holds the index's lock against git running at the same time.
if [[ -n "$(git --no-optional-locks status --porcelain --untracked-files=no 2>/dev/null)" ]]; then
  modified=true
else
  modified=false
fi

echo "STABLE_GIT_BRANCH ${branch}"
echo "STABLE_GIT_COMMIT ${commit}"
echo "STABLE_GIT_MODIFIED ${modified}"
