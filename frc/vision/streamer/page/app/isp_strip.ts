import {Component, Input} from '@angular/core';

import type {TuneStep} from './tune';

/** One stage of the camera's pipeline. */
interface Stage {
  /** The Exposure tab's step which sets this stage, or 'jpeg' for the finished picture. */
  key: TuneStep | 'jpeg';
  name: string;
  /** A note shown in small text under the name. */
  note?: string;
}

const SENSOR: Stage[] = [
  {key: 'shutter', name: 'Shutter'},
  {key: 'gain', name: 'Analog gain'},
];

const PROCESSOR: Stage[] = [
  {key: 'black', name: 'Black level'},
  {key: 'wb', name: 'White balance'},
  {key: 'color', name: 'Color'},
  {key: 'wl', name: 'White level', note: '10 to 8 bit'},
  {key: 'filters', name: 'Sharpen, denoise'},
];

/** Explains where each step is in the camera's pipeline. */
const HERE: Partial<Record<TuneStep, string>> = {
  tags:
    'The page sets up the camera by looking at the black and white on ' +
    'AprilTags, so it needs to find some first.',
  shutter:
    'This happens first. The longer the shutter is open, the more light the ' +
    'camera collects.',
  black:
    "Even in total darkness, the sensor doesn't read zero. The camera " +
    'subtracts that small number so that black comes out black.',
  gain:
    'The sensor boosts its signal before turning it into numbers. Boosting ' +
    'here gives a cleaner picture than brightening it later.',
  wb: 'Next, the camera adjusts red and blue so that white looks white.',
  color: 'Once white looks white, the camera corrects the other colors.',
  wl:
    'This sets how bright the finished picture is. If you change the shutter ' +
    'or the gain, set this again.',
  filters:
    'These are the last changes before the picture is sent. Both change how ' +
    'edges look.',
  verify:
    'This checks the finished picture, the same one the robot uses to find ' +
    'tags.',
};

/**
 * Shows the camera's pipeline as a strip of stages, from light to JPEG.  The stage which the step
 * `at` sets is highlighted, with a sentence about it below.
 */
@Component({
  selector: 'isp-strip',
  template: `
    <div class="isp-strip">
      <div class="isp-part">
        <span class="isp-end">Light</span>
        <span class="isp-arrow">→</span>
        <div class="isp-group">
          <span class="isp-group-name">Sensor</span>
          <ol>
            <li *ngFor="let s of sensor" [class.on]="s.key === lit">
              {{ s.name }}
            </li>
          </ol>
        </div>
      </div>
      <div class="isp-part">
        <span class="isp-arrow">→<small>10 bit</small></span>
        <div class="isp-group">
          <span class="isp-group-name">Processor</span>
          <ol>
            <li *ngFor="let s of processor" [class.on]="s.key === lit">
              {{ s.name }}<small *ngIf="s.note">{{ s.note }}</small>
            </li>
          </ol>
        </div>
        <span class="isp-arrow">→</span>
        <span class="isp-end" [class.on]="lit === 'jpeg'">JPEG</span>
      </div>
    </div>
    <p class="isp-here" *ngIf="here">
      {{ here }}
    </p>
  `,
})
export class IspStrip {
  @Input() at: TuneStep | null = null;
  readonly sensor = SENSOR;
  readonly processor = PROCESSOR;

  /** The stage to highlight.  Verify checks the finished picture, so it highlights the JPEG. */
  get lit(): TuneStep | 'jpeg' | null {
    return this.at === 'verify' ? 'jpeg' : this.at;
  }

  get here(): string | undefined {
    return this.at === null ? undefined : HERE[this.at];
  }
}
