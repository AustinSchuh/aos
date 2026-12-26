import {Component, Input} from '@angular/core';

import {
  type SessionStatus,
  tiltLevel,
  type TiltLevel,
} from '../lib/calibration.js';

/** Returns "x y" for the point `degrees` clockwise from the top of a circle with radius `r`. */
function around(degrees: number, r: number): string {
  const angle = (degrees * Math.PI) / 180;
  return `${(r * Math.sin(angle)).toFixed(2)} ${(-r * Math.cos(angle)).toFixed(2)}`;
}

/**
 * Shows how the board is posed compared to its target, drawn over the live view.  The target's
 * outline hardly shows the tilt or the distance.  The level is large enough to read while holding
 * the board.  It has three parts:
 *
 * - A bubble, for the tilt.  It is on the side of the board which has to be pushed away from the
 *   camera.
 * - A marker on the rim, for how the board is turned in its own plane.  A notch shows where the
 *   marker should be.
 * - A marker on a bar at the side, for how far away the board is.  A gap in the middle shows where
 *   the marker should be.
 *
 * It is drawn in the corner of the image which is farthest from the target.  See tiltLevel, which
 * computes it.
 */
@Component({
  selector: 'tilt-level',
  template: `
    <svg
      class="tile-overlay tilt-level"
      *ngIf="level as l"
      [attr.viewBox]="'0 0 ' + width + ' ' + height"
      role="img"
      [attr.aria-label]="l.text"
    >
      <defs>
        <clipPath id="tilt-level-bar">
          <rect x="-15" y="-100" width="30" height="200" rx="9" />
        </clipPath>
      </defs>
      <g [attr.transform]="place(l)">
        <circle class="dial" r="100" />
        <g [class.there]="l.turned">
          <path class="notch" [attr.d]="arc(-l.notch - 3, l.notch + 3)" />
          <path
            class="edge"
            [attr.d]="tick(-l.notch - 3) + tick(l.notch + 3)"
          />
          <path
            class="to-go"
            *ngIf="l.turn !== null && !l.turned"
            [attr.d]="toGo(l.turn, l.notch)"
          />
          <g
            class="turn-mark"
            *ngIf="l.turn !== null"
            [style.transform]="'rotate(' + l.turn + 'deg)'"
          >
            <path class="mark" d="M0 -98.5L9.5 -82H-9.5Z" />
          </g>
        </g>
        <g transform="scale(0.8)" [class.there]="l.level">
          <circle class="inner" r="100" />
          <path class="cross" d="M-95 0H95M0 -95V95" />
          <circle class="ring" [attr.r]="l.ring * travel + bubble" />
          <g
            class="bubble"
            *ngIf="l.x !== null && l.y !== null"
            [style.transform]="
              'translate(' + l.x * travel + 'px, ' + l.y * travel + 'px)'
            "
          >
            <circle class="mark" [attr.r]="bubble" />
            <circle class="shine" cx="-6" cy="-6.5" r="4.5" />
          </g>
        </g>
        <g
          [attr.transform]="'translate(' + (l.onRight ? -128 : 128) + ' 0)'"
          [class.there]="l.distant"
        >
          <rect class="bar" x="-15" y="-100" width="30" height="200" rx="9" />
          <rect
            class="blurred"
            *ngIf="l.blurredTo !== null"
            x="-15"
            [attr.y]="-l.blurredTo * reach"
            width="30"
            height="200"
            clip-path="url(#tilt-level-bar)"
          />
          <rect
            class="gap"
            x="-15"
            [attr.y]="-gap(l)"
            width="30"
            [attr.height]="2 * gap(l)"
          />
          <path
            class="edge"
            [attr.d]="'M-18 ' + gap(l) + 'H18M-18 ' + -gap(l) + 'H18'"
          />
          <rect class="frame" x="-15" y="-100" width="30" height="200" rx="9" />
          <text y="-84">Far</text>
          <text y="93">Near</text>
          <g
            class="away-mark"
            *ngIf="l.away !== null"
            [style.transform]="'translateY(' + -l.away * reach + 'px)'"
          >
            <rect class="mark" x="-18.5" y="-6" width="37" height="12" rx="5" />
          </g>
        </g>
      </g>
    </svg>
  `,
})
export class TiltLevelView {
  @Input({required: true}) status!: SessionStatus;
  /** The image's size, in pixels. */
  @Input({required: true}) width = 0;
  @Input({required: true}) height = 0;
  @Input() mirrored = false;

  /**
   * The bubble's radius, and how far it can move from the center.  The level is drawn with a
   * radius of 100.
   */
  readonly bubble = 20;
  readonly travel = 76;
  /** How far the bar's marker can move up or down, in the same units. */
  readonly reach = 86;

  get level(): TiltLevel | null {
    return tiltLevel(this.status, this.width, this.height, this.mirrored);
  }

  /**
   * Half the height of the gap on the bar.  The extra 7 leaves room for the marker to fit inside
   * it.
   */
  gap(level: TiltLevel): number {
    return level.gap * this.reach + 7;
  }

  /** Returns the SVG path for an arc along the rim, clockwise from `from` to `to` degrees. */
  arc(from: number, to: number, r = 89.5): string {
    return `M${around(from, r)}A${r} ${r} 0 0 1 ${around(to, r)}`;
  }

  /** Returns the SVG path for a short line across the rim, at `at` degrees. */
  tick(at: number): string {
    return `M${around(at, 81)}L${around(at, 98)}`;
  }

  /**
   * Returns the SVG path for the arc between the marker and the notch, which is how far is left to
   * turn.
   */
  toGo(turn: number, notch: number): string {
    return turn > 0 ? this.arc(notch + 3, turn) : this.arc(turn, -notch - 3);
  }

  /**
   * Returns the SVG transform which puts the level in its corner of the image.  Its diameter is
   * half the image's height.
   */
  place(level: TiltLevel): string {
    const radius = 0.25 * this.height;
    const inset = radius + 0.03 * this.height;
    const x = level.onRight ? this.width - inset : inset;
    const y = level.atBottom ? this.height - inset : inset;
    return `translate(${x} ${y}) scale(${radius / 100})`;
  }
}
