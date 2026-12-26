import {Component} from '@angular/core';

import {
  asksModel,
  constantsEntry,
  guidance,
  isIdentified,
  isRobotName,
  MODEL_CHOICES,
} from '../lib/setup.js';
import {RobotSetup} from './robot_setup';

/**
 * The first card on the Settings tab.  It has the robot's name and camera model, and what is left
 * to set up.
 */
@Component({
  selector: 'setup-panel',
  templateUrl: './setup.ng.html',
})
export class SetupPanel {
  readonly models = MODEL_CHOICES;
  readonly asksModel = asksModel;
  readonly guidance = guidance;
  readonly constantsEntry = constantsEntry;

  /**
   * The name typed and the model chosen.  Null until the user changes them, which shows the
   * robot's.
   */
  private typed: string | null = null;
  private chosen: string | null = null;

  constructor(readonly setup: RobotSetup) {}

  get name(): string {
    return this.typed ?? this.setup.status?.name ?? '';
  }

  set name(name: string) {
    this.typed = name.trim();
  }

  get model(): string {
    const model = this.chosen ?? this.setup.status?.model ?? 'UNKNOWN';
    return isIdentified(model) ? model : 'UNKNOWN';
  }

  set model(model: string) {
    this.chosen = model;
  }

  /** Whether a name was typed which isn't valid. */
  get badName(): boolean {
    return this.name !== '' && !isRobotName(this.name);
  }

  /** Whether there's something new to save. */
  get canSave(): boolean {
    const status = this.setup.status;
    return (
      status !== null &&
      !this.setup.busy &&
      isRobotName(this.name) &&
      (this.name !== status.name ||
        (this.chosen ?? status.model) !== status.model)
    );
  }

  /** Whether any camera has no position on the robot in the constants. */
  get missingPosition(): boolean {
    return (this.setup.status?.cameras ?? []).some((c) => !c.hasPosition);
  }

  async save(): Promise<void> {
    if (!this.canSave) {
      return;
    }
    await this.setup.save(this.name, this.model);
    if (!this.setup.sendError) {
      this.chosen = null;
    }
  }
}
