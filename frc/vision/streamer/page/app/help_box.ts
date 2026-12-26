import {Component, Input} from '@angular/core';

/** How many HelpBoxes have been made, to give each one its own id. */
let helps = 0;

/**
 * A button which opens a help box over the page.
 *
 * There are two kinds.  The main help for a step explains what it is for and how to do it.  Its
 * button says "Help" and is in the upper right corner, and pressing H or ? opens it too.  See
 * toggleHelp.  With `extra` set, it is optional reading instead, and its button has its title and
 * stays where it is put.
 */
@Component({
  selector: 'help-box',
  template: `
    <button
      type="button"
      class="help-open"
      [class.extra]="extra"
      [class.compact]="compact"
      [attr.popovertarget]="id"
      [attr.aria-label]="extra ? null : 'Help: ' + title"
      [title]="extra || compact ? '' : 'Or press H'"
    >
      <b>?</b><span *ngIf="!compact">{{ extra ? title : 'Help' }}</span>
    </button>
    <div class="help" [class.help-main]="!extra" popover [id]="id">
      <div class="help-head">
        <h2>{{ title }}</h2>
        <button
          type="button"
          class="help-close"
          [attr.popovertarget]="id"
          popovertargetaction="hide"
          aria-label="Close"
        >
          ×
        </button>
      </div>
      <ng-content></ng-content>
    </div>
  `,
})
export class HelpBox {
  @Input({required: true}) title = '';
  /** Whether this is optional reading instead of a step's main help. */
  @Input() extra = false;
  /** Whether to shrink the button to only a "?", for a small card. */
  @Input() compact = false;
  readonly id = `help-${++helps}`;
}

/** Whether `target` accepts letters, so that an H or a ? belongs to it. */
function takesLetters(target: EventTarget | null): boolean {
  if (!(target instanceof HTMLElement)) {
    return false;
  }
  if (target instanceof HTMLInputElement) {
    return !['number', 'checkbox', 'range', 'button'].includes(target.type);
  }
  return (
    target instanceof HTMLTextAreaElement ||
    target instanceof HTMLSelectElement ||
    target.isContentEditable
  );
}

/** Handles a key press.  H or ? opens or closes the help, unless it was typed into a field. */
export function toggleHelp(event: KeyboardEvent): void {
  if (
    (event.key !== '?' && event.key.toLowerCase() !== 'h') ||
    event.ctrlKey ||
    event.metaKey ||
    event.altKey ||
    event.repeat ||
    takesLetters(event.target)
  ) {
    return;
  }
  // Close the help which is open.  If none is, open the step's main help.
  const help =
    document.querySelector<HTMLElement>('.help:popover-open') ??
    document.querySelector<HTMLElement>('.help-main');
  if (help) {
    event.preventDefault();
    // TypeScript's DOM types don't have togglePopover yet.
    (help as HTMLElement & {togglePopover(): void}).togglePopover();
  }
}
