// End to end tests of the vision page: the built page, in headless Chrome,
// against the robot simulated (//frc/vision/sim:vision_robot_sim), which runs
// robot_server, web_proxy, calibration_server, camera_streamer and the exposure
// adjuster as on the robot, with fake cameras and a fake starter.  It and
// Chrome run on the amd64 sysroot's libraries, and camera_streamer on its
// GStreamer plugins: the test machines have neither.
//
// The robot keeps its state across the tests, as a robot does, so they run in
// order.  Each saves screenshots, and the robot's log, to the test's
// undeclared outputs.

import {strict as assert} from "node:assert";
import {spawn} from "node:child_process";
import fs from "node:fs";
import net from "node:net";
import os from "node:os";
import path from "node:path";
import {after, before, beforeEach, test} from "node:test";

import {Browser} from "./browser.mjs";

const RUNFILES = process.env.JS_BINARY__RUNFILES;
const runfile = (rlocation) => path.join(RUNFILES, rlocation);
const OUTPUTS = process.env.TEST_UNDECLARED_OUTPUTS_DIR;
const CAMERAS = [0, 2];
// camera_streamer's pipeline (frc/vision/streamer/pipeline.rs), and webrtcbin's.
// The simulated robot streams VP8: Chromium decodes it, but not H.264.
const GSTREAMER_PLUGINS = [
  "app",
  "coreelements",
  "vpx",
  "rtp",
  "rtpmanager",
  "webrtc",
  "nice",
  "dtls",
  "srtp",
  "sctp",
];

// In the page: the Starter tab's rows, {name: state}, or null before any.
const STARTER_STATES = `(() => {
  const doc = document.querySelector('main.embed iframe')?.contentDocument;
  if (!doc) return null;
  const states = {};
  for (const row of doc.querySelectorAll('#status_list tr')) {
    const cells = row.querySelectorAll('td');
    states[cells[0].textContent.trim()] = cells[2].textContent.trim();
  }
  return Object.keys(states).length > 0 ? states : null;
})()`;

let robot;
let robotLog = "";
let browser;
let page;
let origin;
let stateDir;

/** A port nothing is listening on. */
async function freePort() {
  const server = net.createServer();
  await new Promise((resolve) => server.listen(0, "127.0.0.1", resolve));
  const {port} = server.address();
  await new Promise((resolve) => server.close(resolve));
  return port;
}

/** Copies every file in `from` (a runfiles directory) into `to`. */
function copyFiles(from, to) {
  for (const name of fs.readdirSync(from)) {
    const file = path.join(from, name);
    if (fs.statSync(file).isFile()) {
      fs.copyFileSync(file, path.join(to, name));
    }
  }
}

before(async () => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), "vision-robot-"));
  const www = path.join(root, "www");
  stateDir = path.join(root, "state");
  const tls = path.join(root, "tls");
  for (const dir of [www, stateDir, tls]) {
    fs.mkdirSync(dir, {recursive: true});
  }
  // The pages as deployed: the vision page, and the robot's own.
  fs.cpSync(runfile(process.env.VISION_DIR), path.join(www, "vision"), {
    recursive: true,
    dereference: true,
  });
  copyFiles(path.dirname(runfile(process.env.STARTER_HTML)), www);
  copyFiles(path.dirname(runfile(process.env.FIELD_HTML)), www);
  fs.copyFileSync(
    runfile(process.env.TEST_CERT),
    path.join(tls, "server-chain.crt"),
  );
  fs.copyFileSync(
    runfile(process.env.TEST_CERT).replace(/\.crt$/, ".key"),
    path.join(tls, "server.key"),
  );

  const [httpsPort, httpPort, proxyPort, streamerPort] = await Promise.all([
    freePort(),
    freePort(),
    freePort(),
    freePort(),
  ]);
  // The sysroot holding SYSROOT_FILE, usr/lib/os-release.
  const sysroot = path.resolve(
    path.dirname(runfile(process.env.SYSROOT_FILE)),
    "../..",
  );
  const libraries = path.join(sysroot, "usr/lib/x86_64-linux-gnu");
  // camera_streamer's GStreamer plugins, and only those: GStreamer loads
  // every plugin it finds to list what's in it.
  const plugins = path.join(root, "gstreamer-plugins");
  fs.mkdirSync(plugins);
  for (const plugin of GSTREAMER_PLUGINS) {
    const file = `libgst${plugin}.so`;
    fs.symlinkSync(
      path.join(libraries, "gstreamer-1.0", file),
      path.join(plugins, file),
    );
  }
  robot = spawn(
    runfile(process.env.ROBOT_SIM),
    [
      `--config=${runfile(process.env.ROBOT_CONFIG)}`,
      `--constants=${runfile(process.env.ROBOT_CONSTANTS)}`,
      `--data_dir=${www}`,
      `--state_dir=${stateDir}`,
      `--tls_dir=${tls}`,
      `--https_port=${httpsPort}`,
      `--http_port=${httpPort}`,
      `--proxy_port=${proxyPort}`,
      `--camera_streamer_port=${streamerPort}`,
      `--cameras=${CAMERAS.join(",")}`,
    ],
    {
      stdio: ["ignore", "pipe", "pipe"],
      env: {
        ...process.env,
        LD_LIBRARY_PATH: [libraries, process.env.LD_LIBRARY_PATH]
          .filter(Boolean)
          .join(":"),
        GST_PLUGIN_SYSTEM_PATH_1_0: plugins,
        // Its plugin registry, scanned in process: the scanner it would fork
        // is at the sysroot's path, not on the machine.
        GST_REGISTRY_1_0: path.join(root, "gstreamer-registry.bin"),
        GST_REGISTRY_FORK: "no",
      },
    },
  );
  robot.stderr.on("data", (chunk) => (robotLog += chunk));
  await new Promise((resolve, reject) => {
    const timeout = setTimeout(
      () => reject(new Error(`The robot didn't start:\n${robotLog}`)),
      60000,
    );
    robot.stdout.on("data", (chunk) => {
      if (/Serving/.test(chunk)) {
        clearTimeout(timeout);
        resolve();
      }
    });
    robot.on("exit", (code) => {
      clearTimeout(timeout);
      reject(new Error(`The robot exited with ${code}:\n${robotLog}`));
    });
  });
  origin = `https://localhost:${httpsPort}`;
  browser = await Browser.launch(runfile(process.env.CHROME), sysroot);
});

after(async () => {
  await browser?.close();
  robot?.kill("SIGINT");
  if (OUTPUTS) {
    fs.writeFileSync(path.join(OUTPUTS, "robot.log"), robotLog);
    fs.writeFileSync(
      path.join(OUTPUTS, "interfaces.json"),
      JSON.stringify(os.networkInterfaces(), null, 1),
    );
  }
});

beforeEach(async () => {
  await page?.close();
  page = await browser.open(`${origin}/vision/`);
  await page.waitFor(`document.querySelector('vision-app nav')`, {
    what: "the page to load",
  });
});

async function screenshot(name) {
  if (OUTPUTS) {
    fs.writeFileSync(
      path.join(OUTPUTS, `${name}.png`),
      await page.screenshot(),
    );
  }
}

function tab(label) {
  return page.clickButton(label);
}

/**
 * The robot's own settings it saved (SavedCameraSettings.robot), or null
 * before any.
 */
function savedSettings() {
  // Read, not checked for first: the robot may remove it in between.
  let text;
  try {
    text = fs.readFileSync(path.join(stateDir, "camera_settings.json"), "utf8");
  } catch (error) {
    if (error.code === "ENOENT") {
      return null;
    }
    throw error;
  }
  return JSON.parse(text).robot ?? null;
}

/** Waits until `predicate` holds of what the robot saved. */
async function waitForSaved(predicate, what) {
  const deadline = Date.now() + 10000;
  while (!predicate(savedSettings())) {
    assert.ok(
      Date.now() < deadline,
      `Timed out waiting for ${what}; saved: ${JSON.stringify(savedSettings())}`,
    );
    await new Promise((resolve) => setTimeout(resolve, 100));
  }
}

test("the feeds show a tile for each camera", async () => {
  const names = await page.waitFor(
    `(() => {
      const names = [...document.querySelectorAll('.tile-name')]
        .map((e) => e.textContent.trim());
      return names.length === 2 ? names : null;
    })()`,
    {what: "two camera tiles"},
  );
  assert.deepEqual(names, ["Camera 0", "Camera 2"]);
});

test("the feeds play each camera's video, from camera_streamer", async () => {
  // Playing, at half size: camera_streamer's 800x652 of the fake cameras'
  // 1600x1304, and moving on.
  const sizes = await page.waitFor(
    `(() => {
      const videos = [...document.querySelectorAll('video')];
      if (videos.length !== 2 ||
          videos.some((v) => v.videoWidth === 0 || v.currentTime === 0)) {
        return null;
      }
      return videos.map((v) => [v.videoWidth, v.videoHeight]);
    })()`,
    {what: "both cameras' video", timeoutMs: 30000},
  );
  assert.deepEqual(sizes, [
    [800, 652],
    [800, 652],
  ]);
  // Frames keep coming: each video's decoded more of them since.
  const decoded = `[...document.querySelectorAll('video')]
    .map((v) => v.getVideoPlaybackQuality().totalVideoFrames)`;
  const earlier = await page.evaluate(decoded);
  await page.waitFor(
    `(() => {
      const now = ${decoded};
      return now.every((n, i) => n > ${JSON.stringify(earlier)}[i]);
    })()`,
    {what: "more frames", timeoutMs: 10000},
  );
  await screenshot("feeds");
});

test("a camera clicked shows alone, at full size, until clicked again", async () => {
  await page.waitFor(`document.querySelectorAll('camera-tile').length === 2`, {
    what: "both tiles",
  });
  await page.evaluate(`document.querySelectorAll('camera-tile')[1].click()`);
  // Only camera 2, now 1600x1304: camera_streamer's single-camera quality.
  const size = await page.waitFor(
    `(() => {
      const videos = [...document.querySelectorAll('video')];
      if (videos.length !== 1 || videos[0].videoWidth !== 1600 ||
          videos[0].currentTime === 0) {
        return null;
      }
      return [document.querySelector('.tile-name').textContent.trim(),
              videos[0].videoWidth, videos[0].videoHeight];
    })()`,
    {what: "camera 2 alone at full size", timeoutMs: 30000},
  );
  assert.deepEqual(size, ["Camera 2", 1600, 1304]);
  await screenshot("feeds-solo");
  await page.evaluate(`document.querySelector('camera-tile').click()`);
  await page.waitFor(
    `(() => {
      const videos = [...document.querySelectorAll('video')];
      return videos.length === 2 &&
          videos.every((v) => v.videoWidth === 800 && v.currentTime > 0);
    })()`,
    {what: "both cameras at half size again", timeoutMs: 30000},
  );
});

test("every tab shows its own view", async () => {
  const views = {
    Feeds: "main.feeds",
    Exposure: "main.tune",
    Intrinsics: "main.calibrate",
    Settings: "main.settings",
    Field: 'main.embed iframe[src="/field.html"]',
    Starter: 'main.embed iframe[src="/starter.html"]',
  };
  for (const [label, selector] of Object.entries(views)) {
    await tab(label);
    await page.waitFor(`document.querySelector(${JSON.stringify(selector)})`, {
      what: `the ${label} tab`,
    });
    assert.equal(await page.text("nav button.active"), label);
    assert.equal(
      await page.evaluate(`document.querySelectorAll('main').length`),
      1,
      `only the ${label} tab's view shows`,
    );
  }
});

test("the video stays connected while another tab shows", async () => {
  await page.waitFor(
    `(() => {
      const videos = [...document.querySelectorAll('video')];
      if (videos.length !== 2 || videos.some((v) => v.currentTime === 0)) {
        return null;
      }
      window.streamsBefore = videos.map((v) => v.srcObject);
      return true;
    })()`,
    {what: "both cameras' video", timeoutMs: 30000},
  );
  await tab("Settings");
  await page.waitFor(`document.querySelector('main.settings')`, {
    what: "the Settings tab",
  });
  // Long enough for a closed session's new offer to have come.
  await new Promise((resolve) => setTimeout(resolve, 1000));
  await tab("Feeds");
  // The same streams, not new ones from a new connection.
  assert.equal(
    await page.waitFor(
      `(() => {
        const videos = [...document.querySelectorAll('video')];
        if (videos.length !== 2) {
          return null;
        }
        return videos.every((v, i) => v.srcObject === window.streamsBefore[i])
          ? "the same streams"
          : "new streams";
      })()`,
      {what: "the feeds again"},
    ),
    "the same streams",
  );
});

test("a camera whose frames stop says so, until they come again", async () => {
  await page.waitFor(
    `(() => {
      const videos = [...document.querySelectorAll('video')];
      return videos.length === 2 && videos.every((v) => v.currentTime > 0);
    })()`,
    {what: "both cameras' video", timeoutMs: 30000},
  );
  const labels = `[...document.querySelectorAll('.stopped-label')]
    .map((e) => e.textContent.trim())`;
  assert.deepEqual(await page.evaluate(labels), []);
  // Stopping the whole robot stops its frames, as an unplugged camera does.
  robot.kill("SIGSTOP");
  try {
    const stopped = await page.waitFor(
      `(() => { const l = ${labels}; return l.length === 2 ? l : null; })()`,
      {what: "both tiles to say their frames stopped"},
    );
    for (const label of stopped) {
      assert.match(label, /^No image for \d+ s$/);
    }
    await screenshot("stopped");
  } finally {
    robot.kill("SIGCONT");
  }
  await page.waitFor(`${labels}.length === 0`, {
    what: "the frames to come again",
    timeoutMs: 15000,
  });
});

test("the starter tab shows starter's applications, through web_proxy", async () => {
  await tab("Starter");
  const states = await page.waitFor(STARTER_STATES, {
    what: "starter's status in its page",
    timeoutMs: 20000,
  });
  assert.equal(states["robot_server"], "RUNNING");
  assert.equal(states["apriltag_detector0"], "RUNNING");
  assert.equal(states["calibration_server"], "STOPPED");
  assert.equal(
    await page.evaluate(`getComputedStyle(document.querySelector('main.embed iframe')
      .contentDocument.querySelector('table')).tableLayout`),
    "fixed",
  );
  await screenshot("starter");
});

test("the page says what it was built from", async () => {
  // Whatever this build's checkout was: a branch, and a commit or "unknown".
  const line = await page.waitFor(
    `document.querySelector('header .stamp')?.textContent.trim() || null`,
    {what: "the stamp"},
  );
  assert.match(line, /^\S+ @ ([0-9a-f]{9}\+?|unknown)$/);
  await tab("Settings");
  const commit = await page.waitFor(
    `document.querySelector('dd.commit')?.textContent.trim() || null`,
    {what: "the commit"},
  );
  assert.match(commit, /^([0-9a-f]{40}|unknown)$/);
  await screenshot("stamp");
});

test("settings show the robot's constants until something is set", async () => {
  assert.equal(savedSettings(), null);
  await tab("Settings");
  // The test robot's constants: 6 ms, gain 0, once they've come ("–" until then).
  assert.equal(
    await page.waitFor(
      `(() => {
        const text = document.querySelector('.camera-settings .setting-value')
          ?.textContent.trim();
        return text && text !== '–' ? text : null;
      })()`,
      {what: "the constants' exposure"},
    ),
    "6.0 ms",
  );
  assert.equal(
    await page.evaluate(`document.querySelector('#gain').value`),
    "0",
  );
  // A card for each of its calibrations.
  assert.equal(
    await page.waitFor(`document.querySelectorAll('intrinsics-card').length`),
    4,
  );
  await screenshot("settings");
});

test("the exposure dragged is saved on the robot and sent to the cameras", async () => {
  await tab("Settings");
  await page.waitFor(`document.querySelector('#exposure')`);
  for (const position of [400, 450, 500, 550, 600]) {
    await page.setInput("#exposure", position);
  }
  await waitForSaved((s) => s?.exposure_100us === 33, "the exposure");

  // A new page reads it back from the cameras' channel.
  await page.close();
  page = await browser.open(`${origin}/vision/`);
  await page.waitFor(`document.querySelector('vision-app nav')`);
  await tab("Settings");
  await page.waitFor(
    `document.querySelector('.camera-settings .setting-value')?.textContent.trim() === '3.3 ms'`,
    {what: "the saved exposure"},
  );
});

test("auto exposure is saved as 0, and the gain alongside", async () => {
  await tab("Settings");
  await page.waitFor(
    `document.querySelector('.camera-settings .setting-value')?.textContent.trim() === '3.3 ms'`,
    {what: "the saved exposure"},
  );
  await page.click(".setting-auto input");
  await waitForSaved((s) => s?.exposure_100us === 0, "auto exposure");
  await page.setInput("#gain", "2", "change");
  await waitForSaved(
    (s) => s?.exposure_100us === 0 && s?.gain === 2,
    "the gain, keeping auto",
  );
  // Leaving auto goes back to the last manual exposure this page set, or,
  // on a page that set none, the constants' 6 ms.
  await page.click(".setting-auto input");
  await waitForSaved((s) => s?.exposure_100us === 60, "back to manual");
});

test("the robot's own settings download to check in, or go back to constants.json's", async () => {
  await tab("Settings");
  // What the last test left: its own exposure and gain.
  await page.waitFor(`document.querySelector(".camera-settings .own a")`, {
    what: "the offer to check them in",
  });
  const offered = await page.evaluate(`(async () => {
    const href = document.querySelector(".camera-settings .own a").getAttribute("href");
    return await (await fetch(href)).json();
  })()`);
  // Whole, as constants.jinja2.json includes it: the test robot's image
  // size, with the exposure and gain set.
  assert.equal(offered.image_width, 1456);
  assert.equal(offered.image_height, 1088);
  assert.equal(offered.exposure_100us, 60);
  assert.equal(offered.gain, 2);
  await screenshot("own-settings");

  await page.clickButton("use constants.json's");
  await waitForSaved((s) => s === null, "the robot to forget them");
  await page.waitFor(
    `!document.querySelector(".camera-settings .own") &&
     document.querySelector("#gain").value === "0"`,
    {what: "constants.json's settings"},
  );
});

test("focusing: lens, print, the blur and the best, the corners, cancel", async () => {
  await tab("Focus");
  await page.waitFor(
    `[...document.querySelectorAll('.focus-start option')].length === 2`,
    {what: "the cameras to pick from"},
  );
  await page.evaluate(`(() => {
    const select = document.querySelector('.focus-start select');
    select.selectedIndex = 1;
    select.dispatchEvent(new Event('change'));
  })()`);
  await page.clickButton("Start focusing");
  await page.waitFor(
    `document.querySelector('.focus-live h2')?.textContent.trim() === 'Focusing camera 2'`,
    {what: "the focus session", timeoutMs: 20000},
  );

  // The lens: 3 mm at f/1.1 on the OV2311's 3 um pixels, 2 px of blur
  // allowed, focused at its hyperfocal distance: put the target 1.37 m away.
  const lensInput = (n) => `.lens-form label:nth-child(${n}) input`;
  await page.waitFor(`document.querySelector('${lensInput(3)}') !== null`, {
    what: "the lens card",
  });
  await page.setInput(lensInput(3), "3");
  await page.setInput(lensInput(4), "1.1");
  await screenshot("focus-lens-unset");
  await page.evaluate(`document.querySelector('.lens-focus button').click()`);
  await page.waitFor(
    `/target goes 1\\.37 m from the camera/.test(document.querySelector('.focus-live .guidance')?.textContent ?? '')`,
    {what: "where to put the target"},
  );
  await page.waitFor(`document.querySelector('.dof-chart path') !== null`, {
    what: "the blur against distance",
  });
  await screenshot("focus-lens");

  // The print, measured.
  await page.clickButton("Next: print and measure");
  await page.setInput(".print-form label:nth-child(1) input", "149.4");
  await page.setInput(".print-form label:nth-child(2) input", "150.3");
  // No live view on this step: how to print and measure, drawn.
  assert.ok(
    await page.evaluate(`document.querySelector('.print-howto') !== null`),
  );
  assert.ok(
    await page.evaluate(
      `document.querySelector('.focus-live camera-tile') === null`,
    ),
  );
  await screenshot("focus-print");
  await page.evaluate(`document.querySelector('.print-form button').click()`);
  await page.waitFor(
    `/Stretched 0\\.6%/.test(document.querySelector('.focus-live .guidance')?.textContent ?? '')`,
    {what: "the print's check"},
  );
  assert.ok(
    await page.evaluate(
      `[...document.querySelectorAll('.focus-side a')].some((a) => a.getAttribute('href') === '/calibration/focus_target_1.pdf' && a.getAttribute('download') === 'focus_target_1.pdf')`,
    ),
  );
  const sheet = await page.evaluate(`(async () => {
    const response = await fetch('/calibration/focus_target_1.pdf');
    return {status: response.status, type: response.headers.get('content-type'),
            text: await response.text()};
  })()`);
  assert.equal(sheet.status, 200);
  assert.match(sheet.text, /^%PDF-1\.4/);
  // PDF strings escape their parentheses.
  assert.match(sheet.text, /Actual size \\\(100%\\\)/);

  // Focusing: the simulated lens goes in and out of focus; the blur and the
  // best so far are measured from the middle target.
  await page.clickButton("Next: focus");
  await page.waitFor(
    `(() => {
      const v = [...document.querySelectorAll('.focus-live .readout .value')].map((e) => e.textContent.trim());
      return /^[\\d.]+ px$/.test(v[0]) && /^[\\d.]+ px$/.test(v[1]);
    })()`,
    {what: "the blur, and the best so far", timeoutMs: 20000},
  );
  await page.waitFor(
    `document.querySelector('.trace-chart polyline')?.getAttribute('points')?.split(' ').length > 15`,
    {what: "a few seconds of the trace", timeoutMs: 30000},
  );
  await screenshot("focusing");

  // The corners, compared side against side.
  await tab("Focus");
  await page.evaluate(
    `[...document.querySelectorAll('.focus-rail button')][3].click()`,
  );
  await page.waitFor(
    `(() => {
      const v = [...document.querySelectorAll('.focus-live .readout .value')].map((e) => e.textContent.trim());
      return /^\\d+%$/.test(v[0]) && /^\\d+%$/.test(v[1]);
    })()`,
    {what: "the sides compared", timeoutMs: 20000},
  );
  await screenshot("focus-parallel");

  await page.clickButton("Cancel");
  await page.waitFor(`document.querySelector('.focus-start') !== null`, {
    what: "the session to end",
    timeoutMs: 20000,
  });

  // Starting again starts from the first step, nothing done.
  await page.clickButton("Start focusing");
  await page.waitFor(
    `document.querySelector('.focus-rail button.on') !== null`,
    {
      what: "the focus session again",
      timeoutMs: 20000,
    },
  );
  assert.equal(
    (await page.text(".focus-rail button.on")).trim().split(/\s+/)[0],
    "Lens",
  );
  assert.equal(
    await page.evaluate(
      `document.querySelectorAll('.focus-rail button.done').length`,
    ),
    0,
  );
  await page.clickButton("Cancel");
  await page.waitFor(`document.querySelector('.focus-start') !== null`, {
    what: "the session to end again",
    timeoutMs: 20000,
  });
});

test("tuning: tags, gain, white balance, white level, verify, save, finish", async () => {
  await tab("Exposure");
  await page.waitFor(
    `[...document.querySelectorAll('.tune-start option')].length === 2`,
    {what: "the cameras to pick from"},
  );
  // Tags to print, a sheet each, beside the page.
  await page.evaluate(`(() => {
    const input = document.querySelector('.tune-print input');
    input.value = '3, 7';
    input.dispatchEvent(new Event('input'));
  })()`);
  await page.waitFor(
    `[...document.querySelectorAll('.tune-print a')].map((a) => a.textContent.trim()).join() === 'Tag 3,Tag 7'`,
    {what: "a link to each tag's sheet"},
  );
  const tagSheet = await page.evaluate(`(async () => {
    const href = document.querySelectorAll('.tune-print a')[1].getAttribute('href');
    const response = await fetch(href);
    const download = document.querySelectorAll('.tune-print a')[1].getAttribute('download');
    return {href, download, status: response.status, text: await response.text()};
  })()`);
  assert.equal(tagSheet.href, "tags/apriltag_36h11_7.pdf");
  // Clicking it downloads the sheet, under its own name.
  assert.equal(tagSheet.download, "apriltag_36h11_7.pdf");
  assert.equal(tagSheet.status, 200);
  assert.match(tagSheet.text, /^%PDF-1\.4/);
  assert.match(tagSheet.text, /AprilTag 36h11, ID 7/);
  await page.clickButton("Start tuning");
  await page.waitFor(
    `/^Tuning camera \\d+$/.test(document.querySelector('.tune-live h2')?.textContent.trim() ?? '')`,
    {what: "the tuning session", timeoutMs: 20000},
  );
  const camera = Number(
    (await page.text(".tune-live h2")).trim().split(" ").pop(),
  );
  // The simulated camera's two tags, found in its raw frames.
  await page.waitFor(
    `document.querySelectorAll('.tune-table tr').length === 3`,
    {what: "the two tags", timeoutMs: 20000},
  );
  await screenshot("tune-tags");

  // Each button waits while the last command is sent: click once it's back.
  const click = async (label) => {
    await page.waitFor(
      `[...document.querySelectorAll('button')].some((b) => b.textContent.trim() === ${JSON.stringify(label)} && !b.disabled)`,
      {what: `${label}, enabled`, timeoutMs: 10000},
    );
    await page.clickButton(label);
  };
  const rail = (n) =>
    page.evaluate(
      `[...document.querySelectorAll('.focus-rail button')][${n}].click()`,
    );
  const guidance = () => page.text(".tune-step .guidance");

  // The gain, from the tags: their white at most 70% of the range.
  await rail(3);
  await page.waitFor(`document.querySelector('.tune-histogram polyline') !== null`, {
    what: "the tags' histogram",
  });
  await click("Set from the tags");
  await page.waitFor(
    `(() => {
      const text = document.querySelector('.tune-step .guidance')?.textContent ?? '';
      const m = /uses (\\d+)%/.exec(text);
      if (m !== null && +m[1] >= 55 && +m[1] <= 71) return true;
      throw new Error(text.trim().slice(0, 100) + ' | ' + document.querySelector('.tune-settings')?.textContent.trim());
    })()`,
    {what: "tag white at about 70%", timeoutMs: 10000},
  );
  await screenshot("tune-gain");

  // White balance: from identity, where the warm light shows, to neutral.
  await rail(4);
  await click("Back to identity");
  await page.waitFor(
    `/blue 0\\.[3-5]/.test(document.querySelector('.tune-step .guidance-why')?.textContent ?? '')`,
    {what: "the warm light, unbalanced", timeoutMs: 10000},
  );
  await click("Solve from the tags");
  await page.waitFor(
    `/red (0\\.9[89]|1\\.0[0-2])\\d*, blue (0\\.9[89]|1\\.0[0-2])/.test(document.querySelector('.tune-step .guidance-why')?.textContent ?? '')`,
    {what: "tag white neutral", timeoutMs: 10000},
  );
  await screenshot("tune-white-balance");

  // White level: tag white at 205.
  await rail(5);
  await click("Set from the tags");
  await page.waitFor(
    `/comes out at 20[3-7]/.test(document.querySelector('.tune-step .guidance')?.textContent ?? '')`,
    {what: "tag white at 205", timeoutMs: 10000},
  );

  // Verify, on the processed picture, then save.
  await rail(8);
  await page.waitFor(
    `(() => {
      const dd = document.querySelector('.tune-step dd');
      return dd !== null && parseInt(dd.textContent) >= 20;
    })()`,
    {what: "frames verified", timeoutMs: 30000},
  );
  await screenshot("tune-verify");
  await click(`Save camera ${camera}`);
  const saveShown = `[...document.querySelectorAll('.tune-step button')].some((b) => b.textContent.trim().startsWith('Save camera'))`;
  const savedNote = `/Saved/.test(document.querySelector('.tune-step .saved-note')?.textContent ?? '')`;
  await page.waitFor(`${savedNote} && !${saveShown}`, {
    what: "saved, with nothing left to save",
    timeoutMs: 10000,
  });
  // Going to another step and back changes nothing, so there's still
  // nothing to save.
  await rail(3);
  await rail(8);
  await new Promise((resolve) => setTimeout(resolve, 1000));
  assert.equal(await page.evaluate(saveShown), false);
  // A change offers to save it; changing it back doesn't.
  await rail(3);
  await click("+");
  await rail(8);
  await page.waitFor(saveShown, {what: "something to save", timeoutMs: 10000});
  await rail(3);
  await click("−");
  await rail(8);
  await page.waitFor(`${savedNote} && !${saveShown}`, {
    what: "nothing to save again",
    timeoutMs: 10000,
  });
  const saved = JSON.parse(
    fs.readFileSync(path.join(stateDir, "camera_settings.json"), "utf8"),
  );
  assert.ok(saved.robot.kayeton.analog_gain > 1);
  const own = saved.cameras.find((c) => c.camera_number === camera);
  assert.ok(own, `camera ${camera}'s own settings`);
  assert.equal(own.settings.kayeton.white_balance.green, 64);
  assert.ok(own.settings.kayeton.white_balance.blue > 120);

  // Auto goes through gain, white balance and white level, showing each and
  // checking it off, and ends on Verify.
  await rail(0);
  await click("Auto");
  await page.waitFor(
    `document.querySelector('.focus-rail button.on')?.firstChild.textContent.trim() === 'Analog gain'`,
    {what: "Auto on the gain", timeoutMs: 10000},
  );
  await page.waitFor(
    `(() => {
      const on = document.querySelector('.focus-rail button.on')?.firstChild.textContent.trim();
      const done = [...document.querySelectorAll('.focus-rail button.done')].map((b) => b.firstChild.textContent.trim());
      if (on === 'Verify and save' && ['Analog gain', 'White balance', 'White level'].every((s) => done.includes(s))) return true;
      throw new Error('on ' + on + ', done ' + done.join(',') + ', guidance ' + document.querySelector('.tune-step .guidance')?.textContent.trim().slice(0, 80));
    })()`,
    {what: "Auto done, on Verify", timeoutMs: 30000},
  );

  await click("Finish");
  await page.waitFor(`document.querySelector('.tune-start') !== null`, {
    what: "the session to end",
    timeoutMs: 20000,
  });
});

test("calibrating: start, captures, export, download, cancel", async () => {
  await tab("Intrinsics");
  await page.waitFor(
    `[...document.querySelectorAll('.calibrate-start option')].length === 2`,
    {what: "the cameras to pick from"},
  );
  await page.evaluate(`(() => {
    const select = document.querySelector('.calibrate-start select');
    select.selectedIndex = 1;
    select.dispatchEvent(new Event('change'));
  })()`);
  await page.setInput(".calibrate-start input[type=number]", "10");
  await page.clickButton("Start");

  // robot_server stops the detectors, starts calibration_server, and it
  // captures the fake camera's board as it moves.
  await page.waitFor(
    `document.querySelector('.calibrate-live h2')?.textContent.trim() === 'Calibrating camera 2'`,
    {what: "the session", timeoutMs: 20000},
  );
  await page.waitFor(
    `(() => {
      const n = document.querySelector('.readout .value')?.textContent.trim();
      return n && Number(n) >= 3;
    })()`,
    {what: "three captures", timeoutMs: 30000},
  );
  // How well the lens is known, the map of where it isn't, and where to put
  // the board next.
  assert.match(
    await page.waitFor(
      `document.querySelectorAll('.readout .value')[1]?.textContent.trim() || null`,
      {what: "the uncertainty"},
    ),
    /^[\d.]+ px$/,
  );
  // The live view is mirrored, as people facing the camera expect.
  assert.equal(
    await page.evaluate(
      `getComputedStyle(document.querySelector('.calibrate-live video')).transform`,
    ),
    "matrix(-1, 0, 0, 1, 0, 0)",
  );
  // The steps beside the live view, one at a time.
  const step = (name) =>
    page.evaluate(`(() => {
      const button = [...document.querySelectorAll('.focus-rail button')]
        .find((b) => b.firstChild.textContent.trim() === ${JSON.stringify(name)});
      if (!button) throw new Error('No step ' + ${JSON.stringify(name)});
      button.click();
      return true;
    })()`);
  await page.waitFor(
    `[...document.querySelectorAll('.calibrate-step button')].some((b) => b.textContent.trim() === 'Skip this target' && !b.disabled)`,
    {what: "a target to skip"},
  );
  await step("Coverage");
  await page.waitFor(`document.querySelector('.uncertainty-ramp') !== null`, {
    what: "the uncertainty map",
  });
  // The session's place is the robot's, not this page's: a second page shows
  // the same step, and a step picked there shows here.
  const railOn = `document.querySelector('.focus-rail button.on')?.firstChild.textContent.trim()`;
  const second = await browser.open(`${origin}/vision/`);
  try {
    await second.waitFor(`document.querySelector('vision-app nav')`);
    await second.clickButton("Intrinsics");
    await second.waitFor(`${railOn} === 'Coverage'`, {
      what: "the second page on Coverage",
      timeoutMs: 10000,
    });
    await second.evaluate(`[...document.querySelectorAll('.focus-rail button')]
      .find((b) => b.firstChild.textContent.trim() === 'Board').click()`);
    await page.waitFor(`${railOn} === 'Board'`, {
      what: "this page following to Board",
      timeoutMs: 10000,
    });
  } finally {
    await second.close();
  }
  await step("Coverage");
  assert.equal(
    await page.evaluate(`document.querySelector('.readout')`),
    null,
    "only the step chosen shows",
  );
  await screenshot("calibrating");

  await step("Camera");
  // The lens: the sensor is known by the image's size, 1600x1304 an OV2311's
  // with its own 3 um pixels.  A 3 mm lens at f/8, focused at its hyperfocal
  // distance, is in focus from 0.10 m, so the moving board stays capturable.
  assert.equal(
    await page.waitFor(
      `document.querySelector('.lens-form select')?.selectedOptions[0]?.textContent.trim() || null`,
      {what: "the sensor"},
    ),
    "OV2311 (1600×1300, 3 µm)",
  );
  const lensInput = (n) => `.lens-form label:nth-child(${n}) input`;
  await page.setInput(lensInput(3), "3");
  await page.setInput(lensInput(4), "8");
  await page.evaluate(`document.querySelector('.lens-focus button').click()`);
  await page.waitFor(
    `[...document.querySelectorAll('.calibrate-lens dd')].some((d) => /^0\\.10 m to ∞$/.test(d.textContent.trim()))`,
    {what: "the distance in focus"},
  );
  await step("Capture");
  await page.waitFor(
    `/in focus\\s+0\\.1 m to\\s+∞/.test(document.querySelector('.readout')?.textContent ?? '')`,
    {what: "the live distance in focus"},
  );

  await step("Coverage");
  await page.clickButton("Export the images");
  const href = await page.waitFor(
    `(() => {
      const a = [...document.querySelectorAll('a[download]')]
        .find((a) => /Download \\d+ images/.test(a.textContent));
      return a ? a.getAttribute('href') : null;
    })()`,
    {what: "the download link", timeoutMs: 15000},
  );
  // The zip, from robot_server, as the browser downloads it: its directory
  // lists a PNG for each capture exported, and the note.
  const zip = await page.evaluate(`(async () => {
    const response = await fetch(${JSON.stringify(href)});
    const bytes = new Uint8Array(await response.arrayBuffer());
    const view = new DataView(bytes.buffer);
    const end = bytes.length - 22;
    return {
      status: response.status,
      magic: String.fromCharCode(bytes[0], bytes[1]),
      entries: view.getUint16(end + 10, true),
    };
  })()`);
  assert.equal(zip.status, 200);
  assert.equal(zip.magic, "PK");
  const exported = Number(
    /Download (\d+) images/.exec(
      await page.evaluate(`document.body.innerText`),
    )[1],
  );
  assert.ok(exported >= 3);
  assert.equal(zip.entries, exported + 1);

  // While it runs, starter says so.
  await tab("Starter");
  await page.waitFor(`${STARTER_STATES}?.calibration_server === 'RUNNING'`, {
    what: "calibration_server running",
    timeoutMs: 20000,
  });
  assert.equal(
    (await page.evaluate(STARTER_STATES))["apriltag_detector0"],
    "STOPPED",
  );

  // The banner can't end it: that's the Finish step's, which says nothing's
  // saved, and won't until told to throw it away.
  await page.waitFor(`document.querySelector('.banner')`, {what: "the banner"});
  assert.ok(
    !(await page.evaluate(
      `[...document.querySelectorAll('.banner button')].some((b) => b.textContent.trim() === 'Cancel')`,
    )),
  );
  await tab("Intrinsics");
  await step("Finish");
  await page.waitFor(`document.querySelector('.calibrate-end .warn') !== null`, {
    what: "the warning that nothing's saved",
  });
  assert.ok(
    await page.evaluate(
      `[...document.querySelectorAll('.calibrate-end button')].find((b) => b.textContent.trim() === 'End the session').disabled`,
    ),
  );
  await page.evaluate(
    `document.querySelector('.calibrate-end input[type=checkbox]').click()`,
  );
  await page.clickButton("End the session");
  await tab("Starter");
  await page.waitFor(
    `(() => {
      const s = ${STARTER_STATES};
      return s?.calibration_server === 'STOPPED' && s?.apriltag_detector0 === 'RUNNING';
    })()`,
    {what: "the detectors back", timeoutMs: 20000},
  );
  await screenshot("cancelled");
});

// The UDP sockets the robot has open, its WebRTC connections' candidates, by
// local address and port, sorted.
function robotUdpSockets() {
  const addresses = new Map();
  for (const table of ["udp", "udp6"]) {
    const lines = fs
      .readFileSync(`/proc/${robot.pid}/net/${table}`, "utf8")
      .trim()
      .split("\n")
      .slice(1);
    for (const line of lines) {
      const fields = line.trim().split(/\s+/);
      const [address, port] = fields[1].split(":");
      addresses.set(fields[9], `${address}:${parseInt(port, 16)}`);
    }
  }
  const open = [];
  for (const fd of fs.readdirSync(`/proc/${robot.pid}/fd`)) {
    let target;
    try {
      target = fs.readlinkSync(`/proc/${robot.pid}/fd/${fd}`);
    } catch {
      continue; // Closed since it was listed.
    }
    const inode = /^socket:\[(\d+)\]$/.exec(target)?.[1];
    if (inode && addresses.has(inode)) {
      open.push(addresses.get(inode));
    }
  }
  return open.sort();
}

// The robot's UDP sockets once they've stopped changing for a second.
async function settledUdpSockets() {
  let last = robotUdpSockets();
  let since = Date.now();
  const deadline = Date.now() + 15000;
  while (Date.now() < deadline) {
    await new Promise((resolve) => setTimeout(resolve, 100));
    const open = robotUdpSockets();
    if (open.join() !== last.join()) {
      last = open;
      since = Date.now();
    } else if (Date.now() - since >= 1000) {
      return open;
    }
  }
  throw new Error(`The robot's UDP sockets never settled: ${last}`);
}

test("a closed page's connections close, and their sockets with them", async () => {
  await page.close();
  page = null;
  const before = await settledUdpSockets();

  // One page's connections: web_proxy's and camera_streamer's.
  page = await browser.open(`${origin}/vision/`);
  await page.waitFor(
    `document.querySelector('.status.ok') &&
      [...document.querySelectorAll('video')].filter((v) => v.currentTime > 0)
        .length === 2`,
    {what: "the page connected, and its video playing", timeoutMs: 30000},
  );
  const open = robotUdpSockets();
  assert.ok(
    open.length > before.length,
    `${open.length} UDP sockets open, as many as before: ${open}`,
  );

  // A browser keeps checking a connection's candidates as it goes, and the
  // robot mustn't be left listening, or answering with what it freed.
  await page.close();
  page = null;
  assert.deepEqual(await settledUdpSockets(), before);
  assert.equal(robot.exitCode, null, "The robot died");
});

test("the page throws nothing", () => {
  // Video can't start without camera_streamer.
  const unexpected = browser.errors.filter(
    (e) => !/WebSocket|wss:|net::ERR|Failed to load resource/.test(e),
  );
  assert.deepEqual(unexpected, []);
});
