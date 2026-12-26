import {
  AfterViewInit,
  Component,
  ElementRef,
  Input,
  OnChanges,
  ViewChild,
} from '@angular/core';

import {
  displacement,
  displacementField,
  Lens,
  MAP_COLUMNS,
  mapRows,
  offAxisDeg,
} from '../lib/distortion.js';

/**
 * The heatmap's colors, as red, green and blue.  They go from dark blue for no distortion, which
 * nearly matches the panel, to light blue for the most.
 */
export const RAMP = [
  '#0d366b',
  '#184f95',
  '#256abf',
  '#3987e5',
  '#6da7ec',
  '#9ec5f4',
  '#cde2fb',
].map((hex) => [1, 3, 5].map((i) => parseInt(hex.slice(i, i + 2), 16)));

/** The color at `t` along RAMP, where `t` is from 0 to 1. */
export function rampColor(t: number): number[] {
  const position = Math.min(Math.max(t, 0), 1) * (RAMP.length - 1);
  const i = Math.min(Math.floor(position), RAMP.length - 2);
  const f = position - i;
  return RAMP[i]!.map((a, k) => a + (RAMP[i + 1]![k]! - a) * f);
}

/** How many arrows there are across the image. */
const ARROW_COLUMNS = 12;

/**
 * Draws how far a camera's lens is from an ideal one.  See `displacement`.
 *
 * The heatmap shows the distance, in pixels.  Each arrow points from where the lens put a point to
 * where an ideal lens would put it.  The arrows are scaled up or down so that they are easy to
 * see.
 */
@Component({
  selector: 'distortion-map',
  template: `
    <canvas
      #canvas
      (mousemove)="hover($event)"
      (mouseleave)="readout = null"
    ></canvas>
    <div class="distortion-legend">
      <span>0</span>
      <span class="distortion-ramp" [style.background]="rampCss"></span>
      <span>{{ scale | number: '1.1-1' }} px</span>
      <span *ngIf="scaleMax !== null">
        · {{ max | number: '1.1-1' }} px at most here
      </span>
      <span class="distortion-scale" *ngIf="arrowScale !== null">
        arrows ×{{ arrowScale | number: '1.0-1' }}
      </span>
    </div>
    <p class="distortion-readout">
      {{ readout ?? 'Hover to measure a pixel.' }}
    </p>
  `,
})
export class DistortionMap implements AfterViewInit, OnChanges {
  @Input({required: true}) lens!: Lens;
  /** The image's size, in pixels. */
  @Input({required: true}) width!: number;
  @Input({required: true}) height!: number;
  /**
   * The displacement, in pixels, that gets the lightest color and the longest arrow.  Several maps
   * can share one so that they can be compared.  If this map has a bigger displacement, or if this
   * is null, it uses its own largest one.
   */
  @Input() scaleMax: number | null = null;

  @ViewChild('canvas') canvas?: ElementRef<HTMLCanvasElement>;

  /** This map's largest displacement, in pixels. */
  max = 0;
  /** The displacement which gets the lightest color, in pixels. */
  scale = 0;
  /** How many times longer than the real displacement the arrows are drawn. */
  arrowScale: number | null = null;
  /** Describes the displacement under the pointer, or null when the pointer is elsewhere. */
  readout: string | null = null;
  readonly rampCss = `linear-gradient(to right, ${RAMP.map(
    (c) => `rgb(${c.join(',')})`,
  ).join(', ')})`;

  ngAfterViewInit(): void {
    this.draw();
  }

  ngOnChanges(): void {
    this.draw();
  }

  hover(event: MouseEvent): void {
    const canvas = event.target as HTMLCanvasElement;
    const box = canvas.getBoundingClientRect();
    const u = ((event.clientX - box.left) / box.width) * this.width;
    const v = ((event.clientY - box.top) / box.height) * this.height;
    const d = displacement(this.lens, u, v);
    const at = `(${u.toFixed(0)}, ${v.toFixed(0)})`;
    this.readout =
      d === null
        ? `${at}: the calibration doesn't reach here.`
        : `${at}: ${Math.hypot(d[0], d[1]).toFixed(1)} px from where a perfect ` +
          `${this.lens.kannalaBrandt ? 'fisheye' : 'straight-line'} lens would ` +
          `put it, ${offAxisDeg(this.lens, u, v)?.toFixed(0) ?? '?'}° off center.`;
  }

  /**
   * Draws the map.  First the heatmap is drawn and scaled up to fill the canvas, then the arrows.
   */
  private draw(): void {
    const canvas = this.canvas?.nativeElement;
    if (!canvas || !(this.width > 0) || !(this.height > 0)) {
      return;
    }
    const columns = MAP_COLUMNS;
    const rows = mapRows(columns, this.width, this.height);
    const field = displacementField(
      this.lens,
      this.width,
      this.height,
      columns,
      rows,
    );
    this.max = field.max;
    this.scale = Math.max(this.scaleMax ?? 0, field.max);

    // Draw the heatmap on a small canvas with one pixel for each cell.  Gray is where the lens
    // model can't be inverted.
    const heat = document.createElement('canvas');
    heat.width = columns;
    heat.height = rows;
    const heatContext = heat.getContext('2d')!;
    const image = heatContext.createImageData(columns, rows);
    for (let i = 0; i < columns * rows; ++i) {
      const magnitude = Math.hypot(field.dx[i]!, field.dy[i]!);
      const color = Number.isNaN(magnitude)
        ? [60, 60, 60]
        : rampColor(this.scale > 0 ? magnitude / this.scale : 0);
      image.data.set([...color, 255], i * 4);
    }
    heatContext.putImageData(image, 0, 0);

    // Size the canvas to its size on the screen, so that the arrows are sharp.  Drawing the
    // heatmap onto it smooths between the cells.
    const ratio = window.devicePixelRatio || 1;
    const cssWidth = canvas.clientWidth || 320;
    canvas.width = Math.round(cssWidth * ratio);
    canvas.height = Math.round((cssWidth * ratio * this.height) / this.width);
    const context = canvas.getContext('2d')!;
    context.imageSmoothingEnabled = true;
    context.drawImage(heat, 0, 0, canvas.width, canvas.height);

    // Draw an arrow at the center of each cell of a coarser grid.  They are scaled so that a
    // displacement of `scale` is drawn 0.9 of the spacing between arrows long, which keeps them
    // from overlapping.
    const arrowRows = Math.max(
      1,
      Math.round((ARROW_COLUMNS * this.height) / this.width),
    );
    const arrows = displacementField(
      this.lens,
      this.width,
      this.height,
      ARROW_COLUMNS,
      arrowRows,
    );
    const spacing = this.width / ARROW_COLUMNS;
    this.arrowScale = this.scale > 0 ? (0.9 * spacing) / this.scale : null;
    const toCanvas = canvas.width / this.width;
    context.strokeStyle = '#e6e9ee';
    context.fillStyle = '#e6e9ee';
    context.lineWidth = 1.5 * ratio;
    for (let row = 0; row < arrowRows; ++row) {
      for (let column = 0; column < ARROW_COLUMNS; ++column) {
        const i = row * ARROW_COLUMNS + column;
        const [dx, dy] = [arrows.dx[i]!, arrows.dy[i]!];
        const x0 = ((column + 0.5) * this.width) / ARROW_COLUMNS;
        const y0 = ((row + 0.5) * this.height) / arrowRows;
        const [sx, sy] = [x0 * toCanvas, y0 * toCanvas];
        context.beginPath();
        context.arc(sx, sy, 1.5 * ratio, 0, 2 * Math.PI);
        context.fill();
        // Only the dot is drawn where there is no displacement, or where it is too short to see.
        if (this.arrowScale === null || Number.isNaN(dx)) {
          continue;
        }
        const ex = sx + dx * this.arrowScale * toCanvas;
        const ey = sy + dy * this.arrowScale * toCanvas;
        const length = Math.hypot(ex - sx, ey - sy);
        if (length < 2 * ratio) {
          continue;
        }
        context.beginPath();
        context.moveTo(sx, sy);
        context.lineTo(ex, ey);
        // The arrow head.
        const head = Math.min(6 * ratio, length / 2);
        const angle = Math.atan2(ey - sy, ex - sx);
        for (const side of [-1, 1]) {
          context.moveTo(ex, ey);
          context.lineTo(
            ex - head * Math.cos(angle + side * 0.45),
            ey - head * Math.sin(angle + side * 0.45),
          );
        }
        context.stroke();
      }
    }
  }
}
