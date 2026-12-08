import {NgModule} from '@angular/core';
import {FormsModule} from '@angular/forms';
import {BrowserModule} from '@angular/platform-browser';

import {App} from './app';
import {CalibratePanel} from './calibrate';
import {CameraFlashCard} from './camera_flash_card';
import {CameraSettingsCard} from './camera_settings_card';
import {CameraTile} from './camera_tile';
import {DistortionMap} from './distortion_map';
import {FocusPanel} from './focus';
import {FieldOfViewText} from './field_of_view';
import {IntrinsicsCard} from './intrinsics_card';
import {LensCard} from './lens_card';
import {SamplesView} from './samples_view';
import {TunePanel} from './tune';
import {ValidationGridView} from './validation_grid';

@NgModule({
  declarations: [
    App,
    CalibratePanel,
    CameraSettingsCard,
    CameraTile,
    DistortionMap,
    FocusPanel,
    IntrinsicsCard,
    FieldOfViewText,
    CameraFlashCard,
    LensCard,
    SamplesView,
    TunePanel,
    ValidationGridView,
  ],
  imports: [BrowserModule, FormsModule],
  bootstrap: [App],
})
export class AppModule {}
