import {
  AfterViewInit,
  Component,
  ElementRef,
  EventEmitter,
  Input,
  OnChanges,
  Output,
  ViewChild,
} from '@angular/core';

import {Capture, coverage} from '../lib/calibration.js';

/** The coverage grid's cells across, without an uncertainty map; rows follow the image's shape. */
const GRID_COLUMNS = 16;

/**
 * The uncertainty map's colours, each at an uncertainty in pixels, between them blended on a log
 * scale: below the 0.2 px a calibration aims for, it recedes into the dark page; from there each
 * step that matters (0.35, 0.5, 1, 2 px) is its own hue, hot by 2.
 */
const STOPS: readonly (readonly [number, string])[] = [
  [0.05, '#0d366b'],
  [0.1, '#2a78d6'],
  [0.2, '#25b5a8'],
  [0.35, '#7cc94a'],
  [0.5, '#e6d14a'],
  [1, '#f0953f'],
  [2, '#dc3b2b'],
  [5, '#9e1d6e'],
];
const LOW_PX = STOPS[0]![0];
const HIGH_PX = STOPS[STOPS.length - 1]![0];

function hex(colour: string): [number, number, number] {
  return [1, 3, 5].map((i) => parseInt(colour.slice(i, i + 2), 16)) as [
    number,
    number,
    number,
  ];
}

/** Where `px` is along the scale, 0 to 1. */
export function rampPosition(px: number): number {
  return (
    (Math.log10(Math.min(HIGH_PX, Math.max(LOW_PX, px))) - Math.log10(LOW_PX)) /
    (Math.log10(HIGH_PX) - Math.log10(LOW_PX))
  );
}

/** The colour of `px` of uncertainty. */
export function rampColour(px: number): string {
  const x = Math.log10(Math.min(HIGH_PX, Math.max(LOW_PX, px)));
  let i = 0;
  while (i < STOPS.length - 2 && x > Math.log10(STOPS[i + 1]![0])) ++i;
  const x0 = Math.log10(STOPS[i]![0]);
  const x1 = Math.log10(STOPS[i + 1]![0]);
  const u = Math.min(1, Math.max(0, (x - x0) / (x1 - x0)));
  const a = hex(STOPS[i]![1]);
  const b = hex(STOPS[i + 1]![1]);
  return `rgb(${a.map((c, k) => Math.round(c + (b[k]! - c) * u)).join(',')})`;
}

/** The ramp as a CSS gradient, for its legend, each colour where it is. */
export const RAMP_GRADIENT = `linear-gradient(90deg, ${STOPS.map(
  ([px, colour]) => `${colour} ${(100 * rampPosition(px)).toFixed(1)}%`,
).join(', ')})`;

/** The legend's marks: each stop but 0.35 (too near 0.5 to fit), where it is. */
export const RAMP_TICKS = STOPS.filter(([px]) => px !== 0.35).map(([px]) => ({
  label: px >= HIGH_PX ? `${px}+ px` : `${px}`,
  left: 100 * rampPosition(px),
}));

/**
 * Where the lens is uncertain, and where the captures are: calibration_server's uncertainty
 * map (how far off a ray through each part of the image may be, if solved now) under every
 * capture's corners, faint, the selected or newest one's outlined, the target to put the board
 * in next, and the board now.  After a solve, each corner's leftover error as a magnified
 * arrow.  Without a map, a grid shades the cells no capture has reached.  Clicking picks the
 * capture with the nearest corner.
 */
@Component({
  selector: 'samples-view',
  template: `
    <canvas
      #canvas
      [class.mirrored]="mirrored"
      (click)="click($event)"
    ></canvas>
    <div class="uncertainty-ramp" *ngIf="hasMap">
      <span class="ramp" [style.background]="rampGradient"></span>
      <span class="ticks">
        <span *ngFor="let tick of rampTicks" [style.left.%]="tick.left">{{
          tick.label
        }}</span>
      </span>
    </div>
    <div class="samples-legend">
      <span *ngIf="!hasMap">
        <span class="swatch empty"></span>
        no capture yet
      </span>
      <span>
        <span class="swatch dot"></span>
        corners captured
      </span>
      <span *ngIf="target">
        <span class="swatch target"></span>
        put the board here
      </span>
      <span *ngIf="residuals">
        <span class="swatch arrow"></span>
        error ×{{ residualScale }}
      </span>
    </div>
  `,
})
export class SamplesView implements AfterViewInit, OnChanges {
  @Input({required: true}) captures: Capture[] = [];
  @Input({required: true}) width = 0;
  @Input({required: true}) height = 0;
  /** How far off a ray through each cell may be, row-major, gridX × gridY; empty for none. */
  @Input() uncertainty: number[] = [];
  @Input() gridX = 0;
  @Input() gridY = 0;
  /** The target's and the board's outlines, corners x, y around; null for none. */
  @Input() target: number[] | null = null;
  @Input() board: number[] | null = null;
  /** Each capture's corners' errors, in pixels, if solved. */
  @Input() residuals: {dx: number; dy: number}[][] | null = null;
  @Input() selected: number | null = null;
  /** Captures marked to drop. */
  @Input() dropping: ReadonlySet<number> = new Set();
  /** Drawn flipped left to right, as the mirrored live view is (the canvas is flipped by CSS). */
  @Input() mirrored = false;
  @Output() readonly pick = new EventEmitter<number>();

  @ViewChild('canvas') canvas?: ElementRef<HTMLCanvasElement>;

  readonly residualScale = 50;
  readonly rampGradient = RAMP_GRADIENT;
  readonly rampTicks = RAMP_TICKS;

  get hasMap(): boolean {
    return (
      this.gridX > 0 &&
      this.gridY > 0 &&
      this.uncertainty.length === this.gridX * this.gridY
    );
  }

  ngAfterViewInit(): void {
    this.draw();
  }

  ngOnChanges(): void {
    this.draw();
  }

  click(event: MouseEvent): void {
    const canvas = event.target as HTMLCanvasElement;
    const box = canvas.getBoundingClientRect();
    const across = (event.clientX - box.left) / box.width;
    const x = (this.mirrored ? 1 - across : across) * this.width;
    const y = ((event.clientY - box.top) / box.height) * this.height;
    let best = -1;
    let bestDistance = Infinity;
    this.captures.forEach((capture, index) => {
      for (const corner of capture.corners) {
        const distance = Math.hypot(corner.x - x, corner.y - y);
        if (distance < bestDistance) {
          bestDistance = distance;
          best = index;
        }
      }
    });
    if (best >= 0 && bestDistance < this.width / 20) {
      this.pick.emit(best);
    }
  }

  private draw(): void {
    const canvas = this.canvas?.nativeElement;
    if (!canvas || !(this.width > 0) || !(this.height > 0)) {
      return;
    }
    const style = getComputedStyle(canvas);
    const color = (name: string, fallback: string) =>
      style.getPropertyValue(name).trim() || fallback;
    const ratio = window.devicePixelRatio || 1;
    const cssWidth = canvas.clientWidth || 480;
    canvas.width = Math.round(cssWidth * ratio);
    canvas.height = Math.round((cssWidth * ratio * this.height) / this.width);
    const scale = canvas.width / this.width;
    const context = canvas.getContext('2d')!;
    context.fillStyle = color('--bg', '#111418');
    context.fillRect(0, 0, canvas.width, canvas.height);

    if (this.hasMap) {
      // The uncertainty, cell by cell.
      const cellWidth = canvas.width / this.gridX;
      const cellHeight = canvas.height / this.gridY;
      for (let row = 0; row < this.gridY; ++row) {
        for (let column = 0; column < this.gridX; ++column) {
          context.fillStyle = rampColour(
            this.uncertainty[row * this.gridX + column]!,
          );
          context.fillRect(
            Math.floor(column * cellWidth),
            Math.floor(row * cellHeight),
            Math.ceil(cellWidth),
            Math.ceil(cellHeight),
          );
        }
      }
    } else {
      this.drawCoverage(context, canvas, color);
    }

    // Every capture's corners.
    const highlight =
      this.selected ??
      (this.captures.length > 0 ? this.captures.length - 1 : null);
    const radius = 1.6 * ratio;
    this.captures.forEach((capture, index) => {
      if (index === highlight) {
        return;
      }
      context.fillStyle = this.dropping.has(index)
        ? color('--bad', '#e25c5c')
        : this.hasMap
          ? color('--text', '#e6e9ee')
          : color('--accent', '#4ea1ff');
      context.globalAlpha = this.dropping.has(index)
        ? 0.8
        : this.hasMap
          ? 0.3
          : 0.55;
      for (const corner of capture.corners) {
        context.beginPath();
        context.arc(corner.x * scale, corner.y * scale, radius, 0, 2 * Math.PI);
        context.fill();
      }
    });
    context.globalAlpha = 1;

    // Each corner's error, magnified.
    if (this.residuals) {
      context.strokeStyle = color('--text', '#e6e9ee');
      context.lineWidth = 1 * ratio;
      this.captures.forEach((capture, index) => {
        const residuals = this.residuals?.[index];
        if (!residuals) {
          return;
        }
        capture.corners.forEach((corner, i) => {
          const r = residuals[i];
          if (!r) {
            return;
          }
          const x = corner.x * scale;
          const y = corner.y * scale;
          context.beginPath();
          context.moveTo(x, y);
          context.lineTo(
            x + r.dx * this.residualScale * scale,
            y + r.dy * this.residualScale * scale,
          );
          context.stroke();
        });
      });
    }

    // The highlighted capture: its corners, larger, and their outline.
    if (highlight !== null && this.captures[highlight]) {
      const corners = this.captures[highlight]!.corners;
      context.fillStyle = color('--ok', '#3ccf6e');
      for (const corner of corners) {
        context.beginPath();
        context.arc(
          corner.x * scale,
          corner.y * scale,
          radius * 1.8,
          0,
          2 * Math.PI,
        );
        context.fill();
      }
      const hull = convexHull(corners.map((c) => [c.x * scale, c.y * scale]));
      if (hull.length > 2) {
        context.strokeStyle = color('--ok', '#3ccf6e');
        context.lineWidth = 2 * ratio;
        context.beginPath();
        hull.forEach(([x, y], i) =>
          i === 0 ? context.moveTo(x, y) : context.lineTo(x, y),
        );
        context.closePath();
        context.stroke();
      }
    }

    // Where to put the board next, dashed, and where it is.
    const quad = (xy: number[]) => {
      context.beginPath();
      for (let i = 0; i < 4; ++i) {
        const x = xy[2 * i]! * scale;
        const y = xy[2 * i + 1]! * scale;
        if (i === 0) context.moveTo(x, y);
        else context.lineTo(x, y);
      }
      context.closePath();
    };
    context.lineWidth = 2 * ratio;
    if (this.board) {
      quad(this.board);
      context.strokeStyle = color('--corners-posed', '#00d9e6');
      context.stroke();
    }
    if (this.target) {
      quad(this.target);
      context.strokeStyle = color('--target', '#ffd166');
      context.setLineDash([6 * ratio, 4 * ratio]);
      context.stroke();
      context.setLineDash([]);
    }
  }

  /** Without an uncertainty map: a grid tinting the cells no capture has reached. */
  private drawCoverage(
    context: CanvasRenderingContext2D,
    canvas: HTMLCanvasElement,
    color: (name: string, fallback: string) => string,
  ): void {
    const rows = Math.max(
      1,
      Math.round((GRID_COLUMNS * this.height) / this.width),
    );
    const counts = coverage(
      this.captures,
      this.width,
      this.height,
      GRID_COLUMNS,
      rows,
    );
    const cellWidth = canvas.width / GRID_COLUMNS;
    const cellHeight = canvas.height / rows;
    context.fillStyle = color('--warn', '#f0b429');
    for (let row = 0; row < rows; ++row) {
      for (let column = 0; column < GRID_COLUMNS; ++column) {
        if (counts[row * GRID_COLUMNS + column] === 0) {
          context.globalAlpha = 0.14;
          context.fillRect(
            column * cellWidth + 1,
            row * cellHeight + 1,
            cellWidth - 2,
            cellHeight - 2,
          );
        }
      }
    }
    context.globalAlpha = 1;
    context.strokeStyle = color('--line', '#2c333d');
    context.lineWidth = 1;
    for (let column = 1; column < GRID_COLUMNS; ++column) {
      context.beginPath();
      context.moveTo(column * cellWidth, 0);
      context.lineTo(column * cellWidth, canvas.height);
      context.stroke();
    }
    for (let row = 1; row < rows; ++row) {
      context.beginPath();
      context.moveTo(0, row * cellHeight);
      context.lineTo(canvas.width, row * cellHeight);
      context.stroke();
    }
  }
}

/** The convex hull of `points`, by Andrew's monotone chain. */
function convexHull(points: [number, number][]): [number, number][] {
  const sorted = [...points].sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  if (sorted.length < 3) {
    return sorted;
  }
  const cross = (
    o: [number, number],
    a: [number, number],
    b: [number, number],
  ) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lower: [number, number][] = [];
  for (const p of sorted) {
    while (
      lower.length >= 2 &&
      cross(lower[lower.length - 2]!, lower[lower.length - 1]!, p) <= 0
    ) {
      lower.pop();
    }
    lower.push(p);
  }
  const upper: [number, number][] = [];
  for (const p of [...sorted].reverse()) {
    while (
      upper.length >= 2 &&
      cross(upper[upper.length - 2]!, upper[upper.length - 1]!, p) <= 0
    ) {
      upper.pop();
    }
    upper.push(p);
  }
  return lower.slice(0, -1).concat(upper.slice(0, -1));
}
