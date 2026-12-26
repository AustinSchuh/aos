import {NgModule} from '@angular/core';
import {FormsModule} from '@angular/forms';
import {BrowserModule} from '@angular/platform-browser';

import {App} from './app';
import {CalibratePanel} from './calibrate';
import {CameraCalibrations} from './camera_calibrations';
import {CameraSettingsCard} from './camera_settings_card';
import {CameraTile} from './camera_tile';
import {DistortionMap} from './distortion_map';
import {FocusPanel} from './focus';
import {HelpBox} from './help_box';
import {IspStrip} from './isp_strip';
import {LensCard} from './lens_card';
import {SamplesView} from './samples_view';
import {SessionButtons} from './session_buttons';
import {SetupPanel} from './setup';
import {StarZoom} from './star_zoom';
import {TiltLevelView} from './tilt_level';
import {TunePanel} from './tune';

@NgModule({
  declarations: [
    App,
    CalibratePanel,
    CameraSettingsCard,
    CameraTile,
    DistortionMap,
    FocusPanel,
    HelpBox,
    IspStrip,
    CameraCalibrations,
    LensCard,
    SamplesView,
    SessionButtons,
    SetupPanel,
    StarZoom,
    TiltLevelView,
    TunePanel,
  ],
  imports: [BrowserModule, FormsModule],
  bootstrap: [App],
})
export class AppModule {}
