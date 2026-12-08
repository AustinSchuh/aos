import {Component, Input} from '@angular/core';

import {FieldOfView} from '../lib/distortion.js';

/** A field of view, as "H° × V°, D° diagonal". */
@Component({
  selector: 'field-of-view',
  template: `{{ deg(fov.horizontal) }} × {{ deg(fov.vertical) }},
    {{ deg(fov.diagonal) }} diagonal`,
})
export class FieldOfViewText {
  @Input({required: true}) fov!: FieldOfView;

  deg(value: number | null): string {
    return value === null ? '?' : `${value.toFixed(1)}°`;
  }
}
