// What the page was built from.  This is stamp.json, next to the page, which
// //tools/build_rules:stamp.bzl writes.

/**
 * The git branch and commit it was built from.  `modified` is whether the tracked files were
 * different from that commit.
 */
export interface Stamp {
  branch: string;
  commit: string;
  modified: boolean;
}

/** Parses the contents of stamp.json.  Returns null if they aren't a stamp. */
export function parseStamp(json: unknown): Stamp | null {
  if (typeof json !== 'object' || json === null) {
    return null;
  }
  const {branch, commit, modified} = json as Record<string, unknown>;
  if (
    typeof branch !== 'string' ||
    typeof commit !== 'string' ||
    typeof modified !== 'boolean'
  ) {
    return null;
  }
  return {branch, commit, modified};
}

/** How many of the commit's hex digits to show where space is short. */
export const SHORT_COMMIT = 9;

/**
 * Formats the stamp as `branch @ commit`, with a short commit.  A "+" at the end means that the
 * files were modified.
 */
export function stampLine(stamp: Stamp): string {
  const commit = /^[0-9a-f]+$/.test(stamp.commit)
    ? stamp.commit.slice(0, SHORT_COMMIT)
    : stamp.commit;
  return `${stamp.branch} @ ${commit}${stamp.modified ? '+' : ''}`;
}
