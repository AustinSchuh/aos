// What the page was built from: stamp.json beside it, from //tools/build_rules:stamp.bzl.

/** The git branch and commit built, and whether the tracked files differed from that commit. */
export interface Stamp {
  branch: string;
  commit: string;
  modified: boolean;
}

/** stamp.json's contents, or null if they aren't a stamp. */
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

/** How many of the commit's hex digits to show where there's little room. */
export const SHORT_COMMIT = 9;

/** The stamp in a few words, as `branch @ commit`, short; "+" if the files were modified. */
export function stampLine(stamp: Stamp): string {
  const commit = /^[0-9a-f]+$/.test(stamp.commit)
    ? stamp.commit.slice(0, SHORT_COMMIT)
    : stamp.commit;
  return `${stamp.branch} @ ${commit}${stamp.modified ? '+' : ''}`;
}
