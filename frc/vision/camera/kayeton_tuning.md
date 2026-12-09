# Tuning a KAYETON AR0234 camera

Notes on how the image settings in `CameraStreamSettings` (and its `kayeton`
table) interact, for tuning a camera by hand and for designing a tuning UI.
Measured on a KYT-U200-2034B (AR0234 colour, Sunplus ISP firmware 13.07.00)
with a Commonlands CIL327 (2.7 mm f/1.5) lens, Nov 2026.

## Signal chain

The knobs, in the order the signal meets them. Each multiplies the signal,
so they trade off against each other, but they differ in noise, clipping and
when they reset.

| #   | Stage               | Knob                                                                                | Units / range                        | Notes                                                                                                                                                                                                                                                                                                                             |
| --- | ------------------- | ----------------------------------------------------------------------------------- | ------------------------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1   | Light               | lens f-number, scene lighting                                                       |                                      | The only things besides exposure that add signal. f/1.5 → f/1.1 is 1.86x.                                                                                                                                                                                                                                                         |
| 2   | Exposure            | `kayeton.shutter_us` (or `exposure_100us`)                                          | µs                                   | More signal, more motion blur.                                                                                                                                                                                                                                                                                                    |
| 3   | Analog gain         | `kayeton.analog_gain` (or integer `gain`)                                           | 1.0 to 14.6, 64 steps                | Lowers read noise relative to the signal up to ~4-8x, then just scales.                                                                                                                                                                                                                                                           |
| 4   | ADC                 |                                                                                     | 10 bit, black ≈ 42, saturates ≈ 1020 | **Clip point 1**: the sensor.                                                                                                                                                                                                                                                                                                     |
| 5   | Sensor digital gain | `kayeton.digital_gain`                                                              | 0 to 15.99, 1/128 steps              | Scales only. Still clips at 1023.                                                                                                                                                                                                                                                                                                 |
| 6   | Sensor colour gains | `kayeton.sensor_color_gains`                                                        | 0 to 15.99 each                      | Per-channel scaling. Clips at 1023.                                                                                                                                                                                                                                                                                               |
| 7   | White balance       | `kayeton.white_balance`                                                             | 64 = 1.0, max 511                    | Per channel, in the ISP.                                                                                                                                                                                                                                                                                                          |
| 8   | Colour matrix       | `kayeton.color_matrix`                                                              | 1.0 = no change, -4 to 3.98          | Mixes channels. Amplifies colour differences ~1.6-2x with the factory matrix. Its unity really is 64: off, or an identity at 64, changes a neutral by < 1%.                                                                                                                                                                       |
| 8a  | 2x gain             | `kayeton.color_double_gain`                                                         | off unless set                       | Colour only: bit 0 of 0x90020130, which the firmware sets at every stream start and video type change; camera_reader clears it. Doubles the signal into stage 9's fixed curve, which tops out at ~950 of 1023: **with it on, anything over ~460 above black clips here**, under half the sensor's range, whatever the tone curve. |
| 9   | Tone curve          | `kayeton.srgb_white_level` (or `srgb_tone_gain`, `linear_tone_gain`, `gamma_table`) | raw value above black → 255          | **Clip point 2**: anything (after 6-8) above the white level is 255.                                                                                                                                                                                                                                                              |
| 10  | Noise filter        | `kayeton.noise_filter`                                                              | OFF / MEDIUM / FULL                  | Smears noise into blotches; no AprilTag benefit. Exact pipeline position unknown.                                                                                                                                                                                                                                                 |
| 11  | Sharpening          | `sharpness` (UVC, min 14), `kayeton.disable_sharpening`                             |                                      | Halos; no AprilTag benefit with linearization.                                                                                                                                                                                                                                                                                    |
| 12  | JPEG                | `kayeton.jpeg_quality`                                                              | 50-95                                | The firmware lowers quality to fit the USB bandwidth, down to 60. Below that it truncates frames.                                                                                                                                                                                                                                 |
| 13  | USB                 | `frame_period`, uvcvideo `bandwidth_quirk_divisor`                                  |                                      | Bandwidth reservation scales with fps / divisor; see below.                                                                                                                                                                                                                                                                       |
| 14  | Detector            | (automatic)                                                                         |                                      | Undoes the sRGB curve on tag edges when `srgb_white_level` / `srgb_tone_gain` is set.                                                                                                                                                                                                                                             |

Brightness of a channel in the output, before the sRGB encoding, is

    out_linear = light × shutter × analog × digital × colour_gain × (WB / 64)
                 / srgb_white_level          (clipped to 1)

and the 8 bit pixel is `255 × sRGB(out_linear)`, then mixed by the colour
matrix. So brightness has many equivalent settings. What differs between
them is noise, blur and clipping:

- **Noise** depends only on the light collected (lens, lighting, shutter) and
  the analog gain. Shot noise sets it in the brights: SNR ≈ √electrons, so
  doubling the shutter is √2 better. Read noise sets it in the shadows:
  about 9 e⁻ at analog 1, 5 e⁻ at 2, 3.5 e⁻ at 4, 3.1 e⁻ at 8. Digital
  gain, colour gains, white balance and the white level change brightness
  only.
- **Blur** depends only on the shutter (1 ms at 3 rad/s is ~2.7 px).
- **Clipping** happens in three places:
  1. **Sensor**: `raw ≥ ~1020`, set by light × shutter × analog × digital ×
     colour gain. Lights in view always clip, so judge on the things that
     matter (tag whites).
  2. **Tone curve**: `(raw − 42) × WB/64 ≥ white level`, per channel. Under
     warm indoor light blue's raw signal is ~0.45x green's. White balance
     multiplies blue by ~2.5-2.8, so blue clips here first even though the
     sensor's blue is nowhere near full.
  3. **Colour matrix**: saturated colours (and a slightly off white
     balance) can be pushed past 255 by the matrix's ~1.6-2x colour gain.
     `--raw_stats` doesn't model this, so leave ~15% margin.

A blue-only sensor gain (6) can't fix blue clipping. The clipping is at
point 2, and the sensor gains are digital. Raise the white level instead.

## What resets what

Writes to the ISP and sensor are volatile, and several things undo them.
`V4L2ReaderBase` re-applies everything after each of these, on the next
frame:

| Event                        | Resets                                                                                                                                   |
| ---------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------- |
| Starting the stream          | Tone curve, noise filter, sharpening gains, colour matrix, sensor analog / digital / colour gains (firmware reloads its register lists). |
| `SetSensorGain` (`gain`)     | Sensor analog gain.                                                                                                                      |
| Switching to manual exposure | Shutter and gain (UVC `auto_exposure`/`exposure_time_absolute` writes reset the vendor shutter and gain to 0).                           |
| Writing UVC `sharpness`      | The 8 sharpening gains.                                                                                                                  |
| Unplugging the camera        | JPEG quality (RAM). White balance and video type persist in the camera.                                                                  |

`shutter_us` overrides `exposure_100us`, and `analog_gain` overrides `gain`.
Both of the older fields are still applied first, then overwritten, so a
frame or two may use them.

## USB bandwidth and JPEG size

The firmware's JPEG rate control aims at ~80% of the isochronous bandwidth
the driver reserved. That reservation is the camera's request divided by
uvcvideo's `bandwidth_quirk_divisor`, rounded up to one of its alt settings
(640, 800, 944, 4096, 10240, 16384… bytes per 125 µs). With divisor 3:

| fps | Reserved | Frame size at Q95, NR off        |
| --- | -------- | -------------------------------- |
| 30  | 33 MB/s  | ~720 kB (full quality)           |
| 60  | 82 MB/s  | ~720 kB (full quality)           |
| 120 | 82 MB/s  | ~540 kB (quality lowered to fit) |

Turning the noise filter off and raising the gain make frames bigger (more
noise to encode). If the reservation is too small even at quality 60, frames
lose their ends. The driver flags those, and `V4L2ReaderBase` drops and
counts them (`bad_frames` in `CameraStatus`). Always set
`frame_period`; OpenCV and other tools default to 30 fps, and uvcvideo keeps
the last rate set.

## Tuning recipe

1. **Shutter** from the motion blur budget: 1.5 ms is the robot's (2.7 px at
   3 rad/s per ms).
2. **White balance** on something white under the real lights. The tag
   border works. Iterate in the processed output, with the colour matrix
   and tone curve already loaded. Because the matrix amplifies errors,
   damp each step (`gain *= sqrt(G / C)` in linear units); a full step
   oscillates. The garage lights here converged in 4 steps to R76 G64 B163.
3. **Analog gain**: raise it until the brightest thing that matters (tag
   whites in the brightest expected lighting) uses ~60-70% of the sensor's
   range. Check with
   `kayeton_camera_cli --raw_stats --raw_stats_roi=x,y,w,h`. Raising it
   further buys little (read noise flattens out past ~4x) and costs headroom.
   This assumes the colour 2x gain (stage 8a) is off, as camera_reader
   leaves it: with it on, only ~45% of the range is usable in colour.
4. **White level** to put tag whites around 190-210 in the output:
   `srgb_white_level ≈ (tag raw − 42) × 255 / 200`, scaled by the white
   balance gain for the limiting channel. Check the predicted clipping with
   `--raw_stats --white_balance=… --srgb_white_level=…`.
5. **Noise filter OFF, `disable_sharpening`, JPEG 95**, then check frames
   aren't flagged (`bad_frames` in `CameraStatus`) at the chosen `frame_period`.
6. **Colour matrix**: factory for now; fit one from a colour chart under the
   robot's lights when one's available.

The garage result (tag ~200 lux):

```json
"exposure_100us": 15,
"frame_period": {"numerator": 1, "denominator": 60},
"kayeton": {
  "video_type": "COLOR",
  "shutter_us": 1500,
  "analog_gain": 4.0,
  "white_balance": {"red": 76, "green": 64, "blue": 163},
  "srgb_white_level": 1020,
  "jpeg_quality": 95,
  "noise_filter": "OFF",
  "disable_sharpening": true,
  "color_matrix": [1.703125, -0.609375, -0.09375,
                   -0.25, 1.4375, -0.1875,
                   -0.015625, -0.59375, 1.609375]
}
```

These settings measured as follows. 200 frames at 60 fps went through the
production GPU detector, at an outlier-robust corner jitter of 0.075-0.085
px on a 40 px tag. The ThriftyCam at its match settings was 0.23 px on an
88 px tag. Per tag size that's ~1.8-2.1 vs 2.6 per mille.

With an AICO ACOF10118 (3.3 mm f/1.1, ~110° H) in place of the CIL327, Dec
2026, same lights and shutter: re-fit white balance R72 G64 B166, and
`srgb_white_level` ~1190 to bring the brighter tag whites back to ~205.

Those settings were made, and measured, with the firmware's colour 2x gain
on (stage 8a), which nothing knew about then: at analog 4 the tag whites
(~74% of the sensor's range) were clipping inside the ISP, before the tone
curve, so the output still moved with the white level. That's also why
colour looked ~1.4x brighter than mono, and why the white level had to be
found by eye rather than from raw.

### The colour pipeline, Dec 2026

Measured on the AR0234 with the ACOF10118, by loading flat, identity and
scaled identity gamma tables (`kayeton_camera_cli`) and reading the tag
ring's output against its raw values:

    white balance → colour matrix → [2x gain] → fixed curve → gamma table
                  → 1.11 × (c − 34) / 4 → JPEG

- After the gamma table, colour is the same as mono: a flat table of v
  comes out at 1.11 × (v − 34) / 4, R = G = B, slightly compressed at the
  top (896 → 235, not 239).
- Nothing adapts: the same input gives the same table input c whatever the
  table, and nothing drifts after loading one.
- The fixed curve, with the 2x gain off, is mono's within ~5%, except in
  the shadows, where it's ~13% lower; ToneTable uses its own colour curve
  (KayetonCamera::ToneInput::kColor).
- With the 2x gain off (the default now), a tune from raw predicts the
  camera's picture: tag white solved for 205 verified at 208-211.

Re-tuned that way (Exposure tab, then called Tune, Dec 2026), same lights: analog 4.616, WB
73/64/158, `srgb_white_level` 841. The jitter and contrast to noise above
should be re-measured with the 2x gain off.

|                        | CIL327, WL 1020 | ACOF10118, WL 1020 | ACOF10118, WL ~1190 |
| ---------------------- | --------------- | ------------------ | ------------------- |
| Tag size               | 40.7 px         | 47.8 px            | 47.9 px             |
| Contrast / noise       | 39.3            | 50.3               | 50.4                |
| Corner jitter (robust) | 0.085 px        | 0.057 px           | 0.053 px            |
| Jitter / tag size      | 2.08 ‰          | 1.18 ‰             | 1.10 ‰              |
| Detections             | 200/200         | 200/200            | 200/200             |

The hanging tag sits higher in the ACOF10118's frame than it did in the
CIL327's, so the two lenses saw it at different image positions.

## What a tuning UI should show

- **Raw histogram per channel** (`--raw_stats`) for a region the user picks,
  with the sensor clip line. Overlay the predicted tone curve clip line per
  channel, `42 + white_level × 64 / WB`.
- **Headroom**: % of sensor range used by the 99.9th percentile of the
  region. This is the analog gain / shutter target.
- **Noise vs brightness controls kept apart**:
  - one control for light collected (shutter, with its blur in px at a
    reference rotation rate);
  - one for analog gain (with its read noise);
  - one for output brightness (white level).

  Digital and colour gains can stay hidden.

- **White balance from a region**: a damped iterative fit like the recipe.
- **Output clipping per channel** in the processed frame, including the
  colour matrix.
- **Stream health**: actual frame rate, JPEG size vs the USB reservation,
  and the dropped frame counter.
- **Reset awareness**: the camera reverts most settings at stream start, so
  the UI should drive settings through the `/camera` `CameraStreamSettings`
  channel (which `camera_reader` re-applies), not by poking the camera
  directly.
