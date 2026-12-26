// Where the page is in a session's workflow.  The robot keeps this with the session, in
// Session.page_state, so that every page showing the session shows the same thing.  Each panel of
// the page has its own part, stored under its key.  Every change raises the version.

/** A session's page state.  `v` is the version, and the other keys are the panels' parts. */
export interface PageState {
  v: number;
  [panel: string]: unknown;
}

/**
 * Parses Session.page_state.  Text that is empty or isn't a JSON object gives an empty state, at
 * version 0.
 */
export function parsePageState(text: string): PageState {
  if (!text) {
    return {v: 0};
  }
  try {
    const parsed = JSON.parse(text) as unknown;
    if (
      typeof parsed === 'object' &&
      parsed !== null &&
      !Array.isArray(parsed)
    ) {
      const state = parsed as Record<string, unknown>;
      return {...state, v: typeof state['v'] === 'number' ? state['v'] : 0};
    }
  } catch {
    // It isn't a page state, so start over.
  }
  return {v: 0};
}

/** Returns `state` with `panel`'s part changed to `part`, and the version raised by one. */
export function withPart(
  state: PageState,
  panel: string,
  part: unknown,
): PageState {
  return {...state, [panel]: part, v: state.v + 1};
}

/**
 * Whether a page should replace its own state, `local`, with the robot's, `kept`.  `sending` is
 * whether the page has sent a change that may not be in `kept` yet.
 *
 * The higher version wins.  Two pages can also make different changes from the same version, and
 * get the same new version.  The robot keeps the last one sent.  So once this page's change has
 * arrived, it takes whatever the robot has, and the pages agree.
 */
export function takeKept(
  kept: PageState,
  local: PageState,
  sending: boolean,
): boolean {
  if (kept.v !== local.v) {
    return kept.v > local.v;
  }
  return !sending && JSON.stringify(kept) !== JSON.stringify(local);
}

/** Returns the strings in a list, or an empty list if `value` isn't one. */
export function strings(value: unknown): string[] {
  return Array.isArray(value)
    ? value.filter((v): v is string => typeof v === 'string')
    : [];
}

/** Returns `value` if it's a finite number, or null. */
export function numberOrNull(value: unknown): number | null {
  return typeof value === 'number' && Number.isFinite(value) ? value : null;
}
