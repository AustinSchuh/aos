import {Component, EventEmitter, Input, Output} from '@angular/core';

/**
 * The buttons under a session's steps, which are the same on Focus, Exposure and Intrinsics.
 * There is one to save, one to flash the camera if it has flash, and one to leave.  The one to
 * leave says Cancel, and then Done once something has been saved.  If leaving would lose work, it
 * asks first.
 */
@Component({
  selector: 'session-buttons',
  template: `
    <button
      type="button"
      class="save"
      [class.primary]="canSave && !saved"
      (click)="save.emit()"
      [disabled]="busy || saved || !canSave"
    >
      {{ saved ? '✓ ' + savedLabel : saveLabel }}
    </button>
    <button
      type="button"
      class="flash"
      *ngIf="hasFlash"
      [class.primary]="canSave && !flashed"
      (click)="flash.emit()"
      [disabled]="busy || flashing || flashed || !canSave"
    >
      {{
        flashing
          ? 'Flashing…'
          : flashed
            ? '✓ Flashed to the camera'
            : 'Flash to the camera'
      }}
    </button>
    <p class="warn" *ngIf="hasFlash && flashError">
      Flashing failed: {{ flashError }}
    </p>
    <p class="source" *ngIf="hasFlash && stored">
      In the camera now: {{ stored }}
    </p>
    <p class="source" *ngIf="!saved && !canSave && wait">{{ wait }}</p>
    <button
      type="button"
      class="quit"
      *ngIf="!asking"
      [class.primary]="finished"
      (click)="leave()"
      [disabled]="busy"
    >
      {{ leaveLabel }}
    </button>
    <div class="quit-ask" *ngIf="asking">
      <p>{{ loses }}</p>
      <button type="button" class="primary" (click)="asking = false">
        Keep going
      </button>
      <button
        type="button"
        class="quit-anyway"
        (click)="go()"
        [disabled]="busy"
      >
        {{ leaveLabel }} anyway
      </button>
    </div>
  `,
})
export class SessionButtons {
  @Input() busy = false;
  @Input() saved = false;
  @Input() canSave = false;
  @Input() saveLabel = 'Save';
  @Input() savedLabel = 'Saved';
  /**
   * Whether the camera has its own flash.  The result should then be stored there as well as
   * saved.
   */
  @Input() hasFlash = false;
  @Input() flashing = false;
  @Input() flashed = false;
  @Input() flashError = '';
  /** Describes what is in the camera's flash now. */
  @Input() stored = '';
  /** What to do before it can be saved.  Shown while `canSave` is false. */
  @Input() wait = '';
  /**
   * Whether everything is done, so that leaving is the next thing to do.  This highlights the
   * button.
   */
  @Input() finished = false;
  /** What is lost by leaving now, which is asked about first.  Empty if nothing is. */
  @Input() loses = '';
  @Output() readonly save = new EventEmitter<void>();
  @Output() readonly flash = new EventEmitter<void>();
  @Output() readonly quit = new EventEmitter<void>();
  /** Whether it's asking to confirm leaving. */
  asking = false;

  /**
   * The leave button's label.  It is Done if the result was saved or flashed.  Otherwise it is
   * Cancel, because leaving throws the changes away.
   */
  get leaveLabel(): string {
    return this.saved || (this.hasFlash && this.flashed) ? 'Done' : 'Cancel';
  }

  leave(): void {
    if (this.loses) {
      this.asking = true;
    } else {
      this.go();
    }
  }

  go(): void {
    this.asking = false;
    this.quit.emit();
  }
}
