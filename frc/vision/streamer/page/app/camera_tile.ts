import {
  Component,
  ElementRef,
  Input,
  OnChanges,
  ViewChild,
} from '@angular/core';

import {stoppedText} from '../lib/format.js';

/**
 * Shows one camera's video under a header line.  It says "No signal" until the first frame.  If
 * frames stop, the last one is dimmed, with how long ago it came.
 */
@Component({
  selector: 'camera-tile',
  templateUrl: './camera_tile.ng.html',
})
export class CameraTile implements OnChanges {
  @Input({required: true}) camera!: number;
  @Input() stream: MediaStream | null = null;
  @Input() line = '';
  /** How long it has been since the stream's last new frame, in ms. */
  @Input() stoppedMs = 0;

  @ViewChild('video', {static: true}) video!: ElementRef<HTMLVideoElement>;

  /** Whether the video has started playing. */
  playing = false;

  /** What to say if frames have stopped, or null. */
  get stopped(): string | null {
    return this.stream && this.playing ? stoppedText(this.stoppedMs) : null;
  }

  ngOnChanges(): void {
    const video = this.video.nativeElement;
    if (video.srcObject !== this.stream) {
      video.srcObject = this.stream;
      this.playing = false;
    }
  }
}
