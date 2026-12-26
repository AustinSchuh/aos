import {
  AfterViewInit,
  Component,
  ElementRef,
  Input,
  NgZone,
  OnDestroy,
  ViewChild,
} from '@angular/core';

/** How many black and white wedges the star has.  This has to match kSpokes in focus_target.h. */
const SPOKES = 24;
/**
 * Where the transfer function of a defocus disk is first zero.  A disk with a diameter of b pixels
 * blurs away a pattern with a frequency of f cycles per pixel when b f = 1.2197.
 */
const DISK_ZERO = 1.2197;

/**
 * Returns the radius, in image pixels, of the circle inside which the star's spokes blur into
 * gray.  `blurPx` is the diameter of the blur disk.
 *
 * The star has n = SPOKES / 2 cycles around it, so at radius r its frequency is f = n / (2 pi r).
 * It blurs away when b f = 1.2197, which solves to r = b n / (2 pi 1.2197).
 */
function circleRadiusPx(blurPx: number): number {
  return (blurPx * (SPOKES / 2)) / (2 * Math.PI * DISK_ZERO);
}

/**
 * Returns how far from a star's center to show, in image pixels.  It is far enough to see the
 * spokes blur together, but not past the edge of the star.
 */
export function zoomHalfPx(blurPx: number | null, radiusPx: number): number {
  const circle = blurPx !== null ? circleRadiusPx(blurPx) : 0;
  return Math.min(radiusPx, Math.max(5 * circle, 0.3 * radiusPx, 12));
}

/**
 * Shows a focus target's star magnified from the live video, with a circle where its spokes blur
 * together.  That circle is only a few pixels wide in the video, which is too small to see at the
 * size the page shows it.
 *
 * It draws on every animation frame, and outside Angular's zone so that Angular doesn't check for
 * changes each time.  It copies from `source`, the live view's own video.  A hidden video of our
 * own wouldn't work, because browsers pause muted video which is out of sight.
 */
@Component({
  selector: 'star-zoom',
  template: `<canvas #canvas width="480" height="480"></canvas>`,
})
export class StarZoom implements AfterViewInit, OnDestroy {
  @Input() source: HTMLVideoElement | null = null;
  /** The star's center and radius, and the image's width.  All are in image pixels. */
  @Input() x = 0;
  @Input() y = 0;
  @Input() radiusPx = 0;
  @Input() imageWidth = 0;
  /**
   * The star's blur in pixels, or null if it wasn't measured.  `ok` is whether that is within the
   * blur allowed.
   */
  @Input() blurPx: number | null = null;
  @Input() ok = false;
  /**
   * How far from the center to show, in image pixels.  Set this to show several stars at the same
   * scale.  Null picks one to suit this star.
   */
  @Input() halfPx: number | null = null;

  @ViewChild('canvas') private canvas?: ElementRef<HTMLCanvasElement>;
  /** The pending requestAnimationFrame. */
  private frame = 0;

  constructor(private readonly zone: NgZone) {}

  ngAfterViewInit(): void {
    this.zone.runOutsideAngular(() => this.draw());
  }

  ngOnDestroy(): void {
    cancelAnimationFrame(this.frame);
  }

  /** Draws the star and its circle, and schedules the next frame. */
  private draw(): void {
    this.frame = requestAnimationFrame(() => this.draw());
    const video = this.source;
    const canvas = this.canvas?.nativeElement;
    const context = canvas?.getContext('2d');
    if (!video || !canvas || !context) {
      return;
    }
    context.fillStyle = '#000';
    context.fillRect(0, 0, canvas.width, canvas.height);
    if (!video.videoWidth || !this.imageWidth || !this.radiusPx) {
      return;
    }
    const circle = this.blurPx !== null ? circleRadiusPx(this.blurPx) : 0;
    const half = this.halfPx ?? zoomHalfPx(this.blurPx, this.radiusPx);
    // Image pixels to video pixels.  The stream can be smaller than the camera's image.
    const scale = video.videoWidth / this.imageWidth;
    context.imageSmoothingEnabled = false;
    context.drawImage(
      video,
      (this.x - half) * scale,
      (this.y - half) * scale,
      2 * half * scale,
      2 * half * scale,
      0,
      0,
      canvas.width,
      canvas.height,
    );
    if (circle > 0) {
      const zoom = canvas.width / (2 * half);
      context.strokeStyle = this.ok ? '#3ccf6e' : '#ffd166';
      context.lineWidth = 4;
      context.beginPath();
      context.arc(
        canvas.width / 2,
        canvas.height / 2,
        circle * zoom,
        0,
        2 * Math.PI,
      );
      context.stroke();
    }
  }
}
