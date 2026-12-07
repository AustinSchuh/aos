// Where the page is in a session's workflow, kept with the session on the robot (Session.page_state)
// so every page showing the session mirrors it: each panel's part, by its key, and a version
// which every change raises.

/** A session's page state: `v`, and each panel's part. */
export interface PageState {
  v: number;
  [panel: string]: unknown;
}

/** The page state in a Session, as kept: empty or not JSON is none yet. */
export function parsePageState(text: string): PageState {
  if (!text) {
    return {v: 0};
  }
  try {
    const parsed = JSON.parse(text) as unknown;
    if (typeof parsed === 'object' && parsed !== null && !Array.isArray(parsed)) {
      const state = parsed as Record<string, unknown>;
      return {...state, v: typeof state['v'] === 'number' ? state['v'] : 0};
    }
  } catch {
    // Not ours: start over.
  }
  return {v: 0};
}

/** `state` with `panel`'s part changed, one version on. */
export function withPart(
  state: PageState,
  panel: string,
  part: unknown,
): PageState {
  return {...state, [panel]: part, v: state.v + 1};
}

/**
 * Whether a page holding `local` should take `kept`, the robot's: if it's newer, or another
 * page's change at the same version once this page has no change of its own on the way (the
 * last one sent wins, so the pages agree).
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

/** A list of strings in a part, or none. */
export function strings(value: unknown): string[] {
  return Array.isArray(value)
    ? value.filter((v): v is string => typeof v === 'string')
    : [];
}

/** A number in a part, or null. */
export function numberOrNull(value: unknown): number | null {
  return typeof value === 'number' && Number.isFinite(value) ? value : null;
}
