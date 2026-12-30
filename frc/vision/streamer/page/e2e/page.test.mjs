// End to end tests of the vision page.  They run the built page in headless
// Chrome, against a simulated robot (//frc/vision/sim:vision_robot_sim).  The
// simulation runs the robot's real servers, with fake cameras and a fake
// starter.
//
// The test machines don't have the libraries that Chrome and the simulation
// need, or GStreamer's plugins.  So those come from the amd64 sysroot.
//
// The tests share one robot, which keeps its state from one test to the next.
// So they have to run in order.  They save screenshots and the robot's log to
// the test's undeclared outputs.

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
// The plugins used by camera_streamer's pipeline
// (frc/vision/streamer/pipeline.rs) and by webrtcbin.  The simulated robot
// streams VP8, because Chromium can decode that, but not H.264.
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

// A script that returns the rows of the Starter tab as {name: state}, or null
// if there aren't any yet.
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

// A script that returns the same thing from starter's Status message, through
// robot_server.  Use this during a session, when the page can't show the
// Starter tab.
const STARTER_API = `fetch('/api/latest?name=/aos&type=aos.starter.Status&max_vector_size=100')
  .then((r) => (r.ok ? r.json() : null))
  .then((latest) => latest && Object.fromEntries(
    latest.message.statuses.map((a) => [a.name, a.state])))`;

let robot;
let robotLog = "";
let browser;
let page;
let origin;
let stateDir;

/** Returns a port that nothing is listening on. */
async function freePort() {
  const server = net.createServer();
  await new Promise((resolve) => server.listen(0, "127.0.0.1", resolve));
  const {port} = server.address();
  await new Promise((resolve) => server.close(resolve));
  return port;
}

/**
 * Copies every file in the directory `from` to the directory `to`.
 * Subdirectories are skipped.
 */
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
  // Lay out the pages the way they are deployed, with the vision page and the
  // robot's other pages.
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
  // SYSROOT_FILE is usr/lib/os-release, so the sysroot is two directories above
  // the one it is in.
  const sysroot = path.resolve(
    path.dirname(runfile(process.env.SYSROOT_FILE)),
    "../..",
  );
  const libraries = path.join(sysroot, "usr/lib/x86_64-linux-gnu");
  // Make a directory with only the GStreamer plugins that camera_streamer uses.
  // GStreamer loads every plugin it finds to see what it contains.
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
        // Scan the plugins in the simulation's process.  GStreamer would
        // otherwise run a scanner program from a path that is only valid inside
        // the sysroot.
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
 * Returns the settings the robot saved for itself (SavedCameraSettings.robot),
 * or null if there aren't any.
 */
function savedSettings() {
  // Read the file without checking that it exists first, because the robot
  // could remove it in between.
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

/** Waits until `predicate` returns true for the robot's saved settings. */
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
  // The video is playing at half size.  The fake cameras are 1600x1304, and
  // camera_streamer sends 800x652.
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
  // Check that each video decodes more frames, so the video isn't stuck.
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
  // Only camera 2 shows.  It is 1600x1304 now, because camera_streamer sends a
  // single camera at full size.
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
    Logs: 'main.embed iframe[src="/logs.html"]',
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
  // If the page had closed its session, this is long enough for a new offer to
  // arrive.
  await new Promise((resolve) => setTimeout(resolve, 1000));
  await tab("Feeds");
  // The page still has the same streams, so it didn't make a new connection.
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
  // Pausing the whole robot stops its frames, like unplugging a camera does.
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
  // This depends on the checkout that was built.  It is a branch, and then a
  // commit or "unknown".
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
  // The test robot's constants are 6 ms and a gain of 0.  The page shows "–"
  // until they arrive.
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
  // There is a card for each of the robot's calibrations.
  assert.equal(
    await page.waitFor(
      `[...document.querySelectorAll('.camera-calibration')].filter((e) => !e.textContent.includes('No calibration')).length`,
    ),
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

  // A new page reads the exposure back from the cameras' channel.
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
  // Turning auto off goes back to the last manual exposure that was set on this
  // page.  This page didn't set one, so it goes back to the constants' 6 ms.
  await page.click(".setting-auto input");
  await waitForSaved((s) => s?.exposure_100us === 60, "back to manual");
});

test("the robot's own settings download to check in, or go back to constants.json's", async () => {
  await tab("Settings");
  // The last test left the robot with its own exposure and gain.
  await page.waitFor(`document.querySelector(".camera-settings .own a")`, {
    what: "the offer to check them in",
  });
  const offered = await page.evaluate(`(async () => {
    const href = document.querySelector(".camera-settings .own a").getAttribute("href");
    return await (await fetch(href)).json();
  })()`);
  // The download has all of the settings, because constants.jinja2.json
  // includes it as it is.  It has the test robot's image size, and the exposure
  // and gain that were set.
  assert.equal(offered.image_width, 1456);
  assert.equal(offered.image_height, 1088);
  assert.equal(offered.exposure_100us, 60);
  assert.equal(offered.gain, 2);
  await screenshot("own-settings");

  await page.clickButton("go back");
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

  // The Lens step.  The lens is 3 mm at f/1.1.  The OV2311 has 3 um pixels, and
  // 2 px of blur is allowed.  For the lens to be focused at its hyperfocal
  // distance, the target goes 1.37 m away.
  const lensInput = (n) => `.lens-form label:nth-child(${n}) input`;
  // The card shows when the session starts, and the pixel size is filled in
  // after the first frame.
  await page.waitFor(
    `Number(document.querySelector('${lensInput(2)}')?.value) > 0`,
    {what: "the lens card, its pixel size from the image's"},
  );
  await page.setInput(lensInput(3), "3");
  await page.setInput(lensInput(4), "1.1");
  await screenshot("focus-lens-unset");
  await page.click(".lens-focus button");
  await page.waitFor(
    `/Put the target 1\\.37 m away/.test(document.querySelector('.focus-live .guidance')?.textContent ?? '')`,
    {what: "where to put the target"},
  );
  await page.waitFor(`document.querySelector('.dof-chart path') !== null`, {
    what: "the blur against distance",
  });
  await screenshot("focus-lens");

  // H opens the step's help, and ? closes it.  Typing them into a text box
  // doesn't.
  const press = (key, on = "document.body") =>
    page.evaluate(
      `${on}.dispatchEvent(new KeyboardEvent('keydown', {key: ${JSON.stringify(key)}, bubbles: true}))`,
    );
  const helpOpen = `document.querySelector('.help:popover-open')`;
  await press("h");
  await page.waitFor(`${helpOpen} !== null`, {what: "help, from H"});
  await screenshot("help");
  await press("?");
  await page.waitFor(`${helpOpen} === null`, {what: "help closed, from ?"});
  await page.evaluate(`(() => {
    const input = document.createElement('input');
    input.id = 'typing';
    document.querySelector('main').append(input);
  })()`);
  await press("h", "document.querySelector('#typing')");
  assert.equal(await page.evaluate(`${helpOpen} === null`), true);
  await page.evaluate(`document.querySelector('#typing').remove()`);

  // The Print step, where the measurements of the printed target are entered.
  await page.clickButton("Next");
  await page.setInput(".print-form label:nth-child(1) input", "149.4");
  await page.setInput(".print-form label:nth-child(2) input", "150.3");
  // This step has no live view.  It shows drawings of how to print and measure
  // the target instead.
  assert.ok(
    await page.evaluate(`document.querySelector('.print-howto') !== null`),
  );
  assert.ok(
    await page.evaluate(
      `document.querySelector('.focus-live camera-tile') === null`,
    ),
  );
  await screenshot("focus-print");
  await page.click(".print-form button");
  await page.waitFor(
    `/Stretched 0\\.6%/.test(document.querySelector('.focus-live .print-check')?.textContent ?? '')`,
    {what: "the print's check"},
  );
  assert.ok(
    await page.evaluate(
      `[...document.querySelectorAll('.focus-live a')].some((a) => a.getAttribute('href') === '/calibration/focus_targets.pdf' && a.getAttribute('download') === 'focus_targets.pdf')`,
    ),
  );
  const sheet = await page.evaluate(`(async () => {
    const response = await fetch('/calibration/focus_targets.pdf');
    return {status: response.status, type: response.headers.get('content-type'),
            text: await response.text()};
  })()`);
  assert.equal(sheet.status, 200);
  assert.match(sheet.text, /^%PDF-1\.4/);
  // Parentheses are escaped in PDF strings.
  assert.match(sheet.text, /Actual size \\\(100%\\\)/);

  // The Focus step.  The simulated lens goes in and out of focus.  The blur and
  // the best blur so far are measured from the middle target.
  await page.clickButton("Next");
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
  // The middle target's star is magnified from the video.  Check that it isn't
  // black.
  await page.waitFor(
    `(() => {
      const canvas = document.querySelector('star-zoom canvas');
      if (!canvas) return false;
      const data = canvas.getContext('2d').getImageData(0, 0, canvas.width, canvas.height).data;
      let lit = 0;
      for (let i = 0; i < data.length; i += 4) {
        if (data[i] + data[i + 1] + data[i + 2] > 300) ++lit;
      }
      return lit > data.length / 4 / 10;
    })()`,
    {what: "the middle star, magnified", timeoutMs: 20000},
  );
  await screenshot("focusing");

  // When the page is reloaded, it opens on the step it was on.  Record
  // everything it shows, to check that no other step shows first.
  await page.browser.send(
    "Page.addScriptToEvaluateOnNewDocument",
    {
      source: `window.shown = [];
        new MutationObserver(() => {
          const main = document.querySelector('vision-app main');
          const button = document.querySelector('.step-rail button.on');
          const on = button?.firstChild?.textContent.trim() ?? '';
          const now = main ? main.className + ' ' + on : '';
          if (now && window.shown.at(-1) !== now) window.shown.push(now);
        }).observe(document, {subtree: true, childList: true, attributes: true});`,
    },
    page.sessionId,
  );
  await page.browser.send("Page.reload", {}, page.sessionId);
  await page.waitFor(`window.shown?.includes('focus Focus')`, {
    what: "the reloaded page on the Focus step",
  });
  assert.equal(await page.evaluate(`window.shown[0]`), "focus Focus");

  // The next step compares the focus of opposite sides of the image.
  await page.evaluate(
    `[...document.querySelectorAll('.step-rail button')][3].click()`,
  );
  await page.waitFor(
    `(() => {
      const v = [...document.querySelectorAll('.focus-live .readout .value')].map((e) => e.textContent.trim());
      return /^\\d+%$/.test(v[0]) && /^\\d+%$/.test(v[1]);
    })()`,
    {what: "the sides compared", timeoutMs: 20000},
  );
  // Each target's star is magnified from the video.  Check that none of them
  // are black.
  await page.waitFor(
    `(() => {
      const stars = [...document.querySelectorAll('.focus-grid star-zoom canvas')];
      return stars.length === 5 && stars.every((canvas) => {
        const data = canvas.getContext('2d').getImageData(0, 0, canvas.width, canvas.height).data;
        let lit = 0;
        for (let i = 0; i < data.length; i += 4) {
          if (data[i] + data[i + 1] + data[i + 2] > 300) ++lit;
        }
        return lit > data.length / 4 / 10;
      });
    })()`,
    {what: "every star, magnified", timeoutMs: 20000},
  );
  await screenshot("focus-parallel");

  // The near limit step says how far away to hold the target, and magnifies its
  // star.
  await page.evaluate(
    `[...document.querySelectorAll('.step-rail button')][4].click()`,
  );
  await page.waitFor(
    `/^(Move it|Hold a target|Still sharp|Too blurry)/.test(document.querySelector('.focus-live .guidance')?.textContent.trim() ?? '') &&
      document.querySelector('.focus-side star-zoom canvas') !== null`,
    {what: "the near limit's check", timeoutMs: 20000},
  );
  await screenshot("focus-near");

  // On the last step, once the result is saved, the Save button is replaced by
  // one to finish.
  await page.evaluate(
    `[...document.querySelectorAll('.step-rail button')][5].click()`,
  );
  assert.ok(
    await page.evaluate(
      `document.querySelector('session-buttons .save').disabled`,
    ),
    "nothing to save before it's measured",
  );
  await page.waitFor(
    `(() => {
      const measure = [...document.querySelectorAll('.focus-live button')].find((b) => b.textContent.trim() === 'Measure');
      if (!measure || measure.disabled) return false;
      measure.click();
      return true;
    })()`,
    {what: "a blur to measure", timeoutMs: 20000},
  );
  await page.waitFor(
    `!document.querySelector('session-buttons .save').disabled`,
    {what: "something to save"},
  );
  // The measurement isn't saved yet, so the button to leave says Cancel.
  assert.equal((await page.text("session-buttons .quit")).trim(), "Cancel");
  await screenshot("focus-glue");
  await page.clickButton("Save");
  await page.waitFor(
    `document.querySelector('session-buttons .quit.primary')?.textContent.trim() === 'Done'`,
    {what: "the button to finish"},
  );
  await screenshot("focus-saved");
  await page.clickButton("Done");
  await page.waitFor(`document.querySelector('.focus-start') !== null`, {
    what: "the session to end",
    timeoutMs: 20000,
  });

  // A new session starts on the first step, with no steps done.
  await page.clickButton("Start focusing");
  await page.waitFor(
    `document.querySelector('.step-rail button.on') !== null`,
    {
      what: "the focus session again",
      timeoutMs: 20000,
    },
  );
  assert.equal(
    (await page.text(".step-rail button.on")).trim().split(/\s+/)[0],
    "Lens",
  );
  assert.equal(
    await page.evaluate(
      `document.querySelectorAll('.step-rail button.done').length`,
    ),
    0,
  );
  // Going to another tab asks first.  The choices are to stay, or to quit and
  // go there.
  await tab("Exposure");
  await page.waitFor(
    `/still focusing/.test(document.querySelector('.leaving')?.textContent ?? '')`,
    {what: "the page to ask"},
  );
  await screenshot("leaving");
  await page.clickButton("Keep going");
  await page.waitFor(`document.querySelector('.leaving') === null`);
  assert.equal(await page.text("nav button.active"), "Focus");
  await tab("Exposure");
  await page.clickButton("Quit and go to Exposure");
  await page.waitFor(`document.querySelector('.tune-start') !== null`, {
    what: "the session to end, and the Exposure tab",
    timeoutMs: 20000,
  });
});

// The robot still has calibration_server's last Status after it stops.  If it was
// stopped during a session, that Status says that the session is running.
test("a session whose server is gone isn't shown", async () => {
  // Opens the page with a Status from a tuning session, sent `ageMs` ago.
  // Returns the tab that the page shows once it has looked at it.
  const shows = async (ageMs) => {
    await page.browser.send(
      "Page.addScriptToEvaluateOnNewDocument",
      {
        source: `(() => {
          const fetched = window.fetch;
          window.fetch = (url, ...rest) => {
            if (!/^\\/api\\/latest.*calibration\\.Status/.test(String(url))) {
              return fetched(url, ...rest);
            }
            window.statusFetches = (window.statusFetches ?? 0) + 1;
            return Promise.resolve(Response.json({
              monotonic_event_time_ns: 1,
              realtime_event_time_ns: 1,
              age_ns: ${ageMs * 1e6},
              message: {state: 'TUNING', session_id: 'old', camera: 0},
            }));
          };
        })()`,
      },
      page.sessionId,
    );
    await page.browser.send("Page.reload", {}, page.sessionId);
    await page.waitFor(`window.statusFetches >= 2`, {
      what: "the page to look at the Status twice",
    });
    return page.text("nav button.active");
  };
  assert.equal(await shows(0), "Exposure");
  assert.equal(await shows(10000), "Feeds");
});

test("tuning: tags, gain, white balance, white level, verify, save, finish", async () => {
  await tab("Exposure");
  await page.waitFor(
    `[...document.querySelectorAll('.tune-start option')].length === 2`,
    {what: "the cameras to pick from"},
  );
  // The page has a link to print each of the tags, one to a sheet.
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
  // The link downloads the sheet with its own file name.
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
  // The simulated camera shows two tags, which are found in its raw frames.
  await page.waitFor(
    `document.querySelectorAll('.tune-table tr').length === 3`,
    {what: "the two tags", timeoutMs: 20000},
  );
  await screenshot("tune-tags");

  const rail = (n) =>
    page.evaluate(
      `[...document.querySelectorAll('.step-rail button')][${n}].click()`,
    );
  const guidance = () => page.text(".tune-step .guidance");
  // The steps are in the same order as the stages of the camera's pipeline,
  // which the strip shows.
  const pipeline = await page.evaluate(
    `[...document.querySelectorAll('.isp-strip li')].map((li) => li.firstChild.textContent.trim())`,
  );
  const steps = await page.evaluate(
    `[...document.querySelectorAll('.step-rail button')].map((b) => b.firstChild.textContent.trim())`,
  );
  assert.deepEqual(steps.slice(1, 7), pipeline.slice(0, 6));
  // The pipeline's help explains every stage.
  await page.evaluate(
    `[...document.querySelectorAll('.tune-live button')].find((b) => /How a camera makes a picture/.test(b.textContent)).click()`,
  );
  const stages = `[...document.querySelectorAll('.help:popover-open .hp-terms dt')].map((dt) => dt.textContent.trim())`;
  await page.waitFor(`${stages}.length > 0`, {what: "the pipeline's help"});
  assert.deepEqual(await page.evaluate(stages), [...pipeline, "JPEG"]);
  await screenshot("tune-pipeline-help");
  await page.evaluate(
    `document.querySelector('.help:popover-open .help-close').click()`,
  );
  await page.waitFor(`document.querySelector('.help:popover-open') === null`);

  // The Shutter step has a calculator instead of a live view.  It finds the
  // longest shutter time that is still sharp.
  await rail(1);
  await page.waitFor(
    `document.querySelector('.shutter-calc') !== null && document.querySelector('.tune-live camera-tile') === null`,
    {what: "the shutter's calculator"},
  );
  await page.setInput("#shutter-ms", "6", "change");
  await page.waitFor(
    `document.querySelector('.shutter-calc .value.bad') !== null`,
    {what: "too much smear", timeoutMs: 10000},
  );
  await screenshot("tune-shutter-smeared");
  await page.waitFor(
    `(() => {
      const use = document.querySelector('.shutter-calc button.primary');
      if (!use || use.disabled) return false;
      use.click();
      return true;
    })()`,
    {what: "the longest shutter that's sharp"},
  );
  await page.waitFor(
    `document.querySelector('.shutter-calc .value.ok') !== null`,
    {what: "little enough smear", timeoutMs: 10000},
  );
  await screenshot("tune-shutter");

  // The Analog gain step.  Setting it from the tags makes their white at most
  // 70% of the range.
  await rail(2);
  await page.clickButton("Set from the tags");
  await page.waitFor(
    `(() => {
      const use = parseInt(document.querySelector('.fill-needle b')?.textContent ?? '');
      const say = document.querySelector('.tune-step .guidance')?.textContent.trim();
      if (use >= 55 && use <= 71 && say === 'Good. Press Next.') return true;
      throw new Error(use + ' | ' + say + ' | ' + document.querySelector('.tune-big')?.textContent.trim());
    })()`,
    {what: "tag white at about 70%", timeoutMs: 10000},
  );
  // The tags' histogram is on the page itself, and not only in the help.
  assert.equal(
    await page.evaluate(
      `[...document.querySelectorAll('.tune-step > .tune-histogram polyline')].filter((l) => l.getBoundingClientRect().width > 0).length`,
    ),
    3,
  );
  // The button to set the gain from the tags is at the bottom, beside Next.
  assert.deepEqual(
    await page.evaluate(
      `[...document.querySelectorAll('.tune-next button')].map((b) => b.textContent.trim())`,
    ),
    ["Set from the tags", "Next: White balance"],
  );
  // The gain buttons are below the histogram.
  assert.equal(
    await page.evaluate(
      `document.querySelector('.tune-gain').getBoundingClientRect().top >= document.querySelector('.tune-step > .tune-histogram').getBoundingClientRect().bottom`,
    ),
    true,
  );
  await screenshot("tune-gain");
  // Next skips Black level.  Only someone who picks that step needs it.
  await page.clickButton("Next: White balance");
  await page.waitFor(
    `document.querySelector('.step-rail button.on')?.firstChild.textContent.trim() === 'White balance'`,
    {what: "White balance, after Analog gain"},
  );
  await rail(3);
  await screenshot("tune-black");

  // The White balance step.  Reset first, which shows the warm light, and then
  // set it so that white is neutral.
  await rail(4);
  // A script that returns how bright the tags' white is in red and in blue,
  // relative to green.
  const cast = `[...document.querySelectorAll('.tune-cast .value')].map((v) => Number(v.textContent))`;
  await page.clickButton("Reset");
  await page.waitFor(
    `(() => { const [red, blue] = ${cast}; return blue >= 0.3 && blue < 0.6; })()`,
    {what: "the warm light, unbalanced", timeoutMs: 10000},
  );
  await page.clickButton("Set from the tags");
  await page.waitFor(
    `(() => {
      const [red, blue] = ${cast};
      return Math.abs(red - 1) <= 0.02 && Math.abs(blue - 1) <= 0.02 &&
        /White\\s+looks white/.test(document.querySelector('.tune-step .guidance')?.textContent ?? '');
    })()`,
    {what: "tag white neutral", timeoutMs: 10000},
  );
  await screenshot("tune-white-balance");

  await rail(5);
  await screenshot("tune-color");

  // The White level step puts the tags' white at 205.
  await rail(6);
  await page.clickButton("Set from the tags");
  await page.waitFor(
    `/^20[3-7]$/.test(document.querySelector('.tune-step .white-now')?.textContent ?? '')`,
    {what: "tag white at 205", timeoutMs: 10000},
  );

  await screenshot("tune-white-level");
  await rail(7);
  await screenshot("tune-filters");

  // The Verify step checks the processed picture.  Save after that.
  await rail(8);
  await page.waitFor(
    `(() => {
      const bar = document.querySelector('.verify-progress progress');
      return bar !== null && bar.value >= 20;
    })()`,
    {what: "frames verified", timeoutMs: 30000},
  );
  await screenshot("tune-verify");
  await page.clickButton("Save");
  const saveShown = `document.querySelector('session-buttons .save')?.disabled === false`;
  const savedNote = `/Saved/.test(document.querySelector('session-buttons .save')?.textContent ?? '')`;
  await page.waitFor(`${savedNote} && !${saveShown}`, {
    what: "saved, with nothing left to save",
    timeoutMs: 10000,
  });
  assert.equal((await page.text("session-buttons .quit")).trim(), "Done");
  // Going to another step and back doesn't change anything, so there is still
  // nothing to save.
  await rail(2);
  await rail(8);
  await new Promise((resolve) => setTimeout(resolve, 1000));
  assert.equal(await page.evaluate(saveShown), false);
  // After a change, there is something to save.  After changing it back, there
  // isn't.
  await rail(2);
  await page.clickButton("Brighter");
  await rail(8);
  await page.waitFor(saveShown, {what: "something to save", timeoutMs: 10000});
  assert.equal((await page.text("session-buttons .quit")).trim(), "Cancel");
  await rail(2);
  await page.clickButton("Darker");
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

  // Auto sets the gain, white balance and white level.  It shows each of those
  // steps and marks it done, and ends on Verify.
  await rail(0);
  await page.clickButton("Auto");
  await page.waitFor(
    `document.querySelector('.step-rail button.on')?.firstChild.textContent.trim() === 'Analog gain'`,
    {what: "Auto on the gain", timeoutMs: 10000},
  );
  await page.waitFor(
    `(() => {
      const on = document.querySelector('.step-rail button.on')?.firstChild.textContent.trim();
      const done = [...document.querySelectorAll('.step-rail button.done')].map((b) => b.firstChild.textContent.trim());
      if (on === 'Verify' && ['Analog gain', 'White balance', 'White level'].every((s) => done.includes(s))) return true;
      throw new Error('on ' + on + ', done ' + done.join(',') + ', guidance ' + document.querySelector('.tune-step .guidance')?.textContent.trim().slice(0, 80));
    })()`,
    {what: "Auto done, on Verify", timeoutMs: 30000},
  );

  // The button says Done or Cancel, depending on whether Auto's settings are
  // the same as the saved ones.
  await page.click("session-buttons .quit");
  await page.waitFor(
    `(() => {
      const anyway = document.querySelector('session-buttons .quit-anyway');
      if (anyway && !anyway.disabled) anyway.click();
      return document.querySelector('.tune-start') !== null;
    })()`,
    {what: "the session to end", timeoutMs: 20000},
  );
});

test("settings show and change what the Exposure tab saved, and can go back", async () => {
  const saved = () => savedSettings()?.kayeton;
  const tuned = saved();
  assert.ok(
    tuned.shutter_us > 0 && tuned.analog_gain >= 1,
    JSON.stringify(tuned),
  );
  await tab("Settings");
  const shown = (ms, gain) =>
    page.waitFor(
      `document.querySelector('.camera-settings .setting-value')?.textContent.trim() === '${ms.toFixed(1)} ms' &&
        Math.abs(Number(document.querySelector('#gain').value) - ${gain}) < 0.006`,
      {what: `${ms} ms and ${gain}`, timeoutMs: 10000},
    );
  await shown(tuned.shutter_us / 1000, tuned.analog_gain);
  // The tuned shutter setting has no auto.
  assert.equal(
    await page.evaluate(`document.querySelector('.setting-auto')`),
    null,
  );
  await screenshot("settings-tuned");
  await page.setInput("#gain", "3.5", "change");
  await waitForSaved((s) => s?.kayeton?.analog_gain === 3.5, "the gain");
  await page.setInput("#exposure", 600);
  await waitForSaved((s) => s?.kayeton?.shutter_us === 3300, "the shutter");
  await shown(3.3, 3.5);
  // The page makes a separate request for whether the robot has its own
  // settings, so wait for the button.
  await page.waitFor(
    `[...document.querySelectorAll('button')].some((b) => b.textContent.trim() === 'go back')`,
    {what: "the way back", timeoutMs: 10000},
  );
  await page.clickButton("go back");
  await waitForSaved(
    (s) =>
      s?.kayeton?.shutter_us === undefined &&
      s?.kayeton?.analog_gain === undefined,
    "the robot to forget them",
  );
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
  await page.clickButton("Start calibrating");

  // robot_server stops the detectors and starts calibration_server.  That
  // captures the fake camera's board as it moves.
  await page.waitFor(
    `document.querySelector('.calibrate-layout h2')?.textContent.trim() === 'Calibrating camera 2'`,
    {what: "the session", timeoutMs: 20000},
  );
  // The Board and Camera steps come first.  Nothing is captured during them,
  // even though the fake camera shows a board.
  const onStep = (name) =>
    page.waitFor(
      `document.querySelector('.step-rail button.on')?.firstChild.textContent.trim() === ${JSON.stringify(name)}`,
      {what: `the ${name} step`},
    );
  await onStep("Board");
  await page.waitFor(`document.querySelector('.board-pick.on') !== null`, {
    what: "the board in use, marked",
  });
  const video = `document.querySelector('.calibrate-live camera-tile') !== null`;
  assert.equal(await page.evaluate(video), false, "no live view on Board");
  await screenshot("calibrating-board");
  // The board's measurements are used as soon as they are typed.  There is no
  // button to press.
  const sessionSquare = (mm) => `(async () => {
    const r = await fetch('/api/latest?name=/calibration&type=frc.vision.calibration.Session&max_vector_size=10');
    return Math.abs((await r.json()).message.board.square_length - ${mm / 1000}) < 1e-6;
  })()`;
  await page.setInput(".board-form label:nth-child(3) input", "41");
  await page.evaluate(
    `document.querySelector('.board-form label:nth-child(3) input').dispatchEvent(new Event('change', {bubbles: true}))`,
  );
  await page.waitFor(sessionSquare(41), {what: "the square typed, in use"});
  await page.waitFor(`document.querySelector('.board-pick.on') === null`, {
    what: "no listed board marked",
  });
  await page.click(".board-pick");
  await page.waitFor(sessionSquare(40), {what: "the board picked, in use"});
  // Next is below everything else on the step.
  await page.waitFor(
    `(() => {
      const next = [...document.querySelectorAll('.calibrate-step button')].find((b) => b.textContent.trim() === 'Next: Camera');
      const picture = document.querySelector('.calibrate-step .board-picture');
      return next && picture && next.getBoundingClientRect().top >= picture.getBoundingClientRect().bottom;
    })()`,
    {what: "Next below the board's picture"},
  );
  await page.clickButton("Next: Camera");
  await onStep("Camera");
  await page.waitFor(
    `Number(document.querySelector('.calibrate-step input[type=number][max="500"]')?.value) > 0`,
    {what: "the captures to collect"},
  );
  await page.setInput('.calibrate-step input[type=number][max="500"]', "20");
  assert.equal(await page.evaluate(video), false, "no live view on Camera");
  // The values are saved as soon as they are typed.
  await page.evaluate(
    `document.querySelector('.calibrate-step input[type=number][max="500"]').dispatchEvent(new Event('change', {bubbles: true}))`,
  );
  await page.setInput("#camera-id", "26-07");
  await page.evaluate(
    `document.querySelector('#camera-id').dispatchEvent(new Event('change', {bubbles: true}))`,
  );
  await page.waitFor(
    `(async () => {
      const r = await fetch('/api/latest?name=/calibration&type=frc.vision.calibration.Session&max_vector_size=10');
      const session = (await r.json()).message;
      return session.camera_id === '26-07' && session.target_captures === 20;
    })()`,
    {what: "the ID and captures typed, kept"},
  );
  await screenshot("calibrating-camera");
  assert.equal(
    await page.evaluate(`(async () => {
      const r = await fetch('/api/latest?name=/calibration&type=frc.vision.calibration.Status&max_vector_size=10');
      return (await r.json()).message.captures;
    })()`),
    0,
  );
  await page.clickButton("Next: Start capturing");
  await onStep("Capture");
  await page.waitFor(
    `(() => {
      const n = document.querySelector('.readout .value')?.textContent.trim();
      return n && Number(n) >= 3;
    })()`,
    {what: "three captures", timeoutMs: 30000},
  );
  // The readout shows the uncertainty of the lens calibration.
  assert.match(
    await page.waitFor(
      `document.querySelectorAll('.readout .value')[1]?.textContent.trim() || null`,
      {what: "the uncertainty"},
    ),
    /^[\d.]+ px$/,
  );
  // Moving the pointer over the map or the video shows the uncertainty at that
  // place.
  for (const [what, over] of [
    ["the map", ".capture-map canvas"],
    ["the video", ".calibrate-live video"],
  ]) {
    await page.waitFor(
      `(() => {
        const at = document.querySelector('${over}');
        const box = at.getBoundingClientRect();
        at.dispatchEvent(new MouseEvent('mousemove', {
          bubbles: true, clientX: box.left + box.width / 3, clientY: box.top + box.height / 3}));
        return true;
      })()`,
    );
    await page.waitFor(
      `/^[\\d.]+ px$/.test(document.querySelector('.hover-px')?.textContent.trim() ?? '')`,
      {what: `the uncertainty under the pointer over ${what}`},
    );
    await screenshot(`calibrating-hover-${what.split(" ")[1]}`);
    await page.evaluate(
      `document.querySelector('${over}').dispatchEvent(new MouseEvent('mouseleave'));
       document.querySelector('.calibrate-live camera-tile').dispatchEvent(new MouseEvent('mouseleave'))`,
    );
    await page.waitFor(`document.querySelector('.hover-px') === null`);
  }
  // The bubble level is drawn over the video, on the other side from the
  // target.  It has a bubble while the camera sees a board.  Turning it off
  // removes it, and the browser remembers that.
  await page.waitFor(
    `document.querySelector('#show-level').checked &&
      ['.bubble', '.turn-mark', '.away-mark'].every(
        (mark) => document.querySelector('.tilt-level ' + mark) !== null)`,
    {what: "the bubble level", timeoutMs: 20000},
  );
  const [dial, live, bar] = await page.evaluate(`(() => {
    const box = (s) => {
      const b = document.querySelector(s).getBoundingClientRect();
      return [b.left, b.top, b.right, b.bottom];
    };
    return [box('.tilt-level .dial'), box('.calibrate-live video'), box('.tilt-level .bar')];
  })()`);
  assert.ok(
    dial[0] >= live[0] &&
      dial[1] >= live[1] &&
      dial[2] <= live[2] &&
      dial[3] <= live[3],
    `the level's at ${dial}, the video ${live}`,
  );
  assert.ok(
    dial[3] - dial[1] > 0.45 * (live[3] - live[1]),
    `${dial} in ${video}`,
  );
  assert.ok(
    bar[0] >= live[0] &&
      bar[2] <= live[2] &&
      (bar[2] <= dial[0] || bar[0] >= dial[2]),
    `the bar's at ${bar}, the level ${dial}, the video ${live}`,
  );
  await screenshot("calibrating-level");
  await page.evaluate(`document.querySelector('#show-level').click()`);
  await page.waitFor(`document.querySelector('.tilt-level') === null`, {
    what: "no level",
  });
  assert.equal(
    await page.evaluate(`localStorage.getItem('vision.calibrate.level')`),
    "0",
  );
  await page.evaluate(`document.querySelector('#show-level').click()`);
  await page.waitFor(`document.querySelector('.tilt-level') !== null`, {
    what: "the level again",
  });
  // The live view is mirrored, because that is what people facing the camera
  // expect.
  assert.equal(
    await page.evaluate(
      `getComputedStyle(document.querySelector('.calibrate-live video')).transform`,
    ),
    "matrix(-1, 0, 0, 1, 0, 0)",
  );
  await screenshot("calibrating-capture");
  // The video doesn't move when the instructions get longer or shorter.
  assert.deepEqual(
    await page.evaluate(`(() => {
      const top = () => document.querySelector('.calibrate-live camera-tile').getBoundingClientRect().top;
      const say = document.querySelector('.from-afar .guidance');
      const why = document.querySelector('.from-afar .guidance-why');
      const was = [say.textContent, why.textContent, top()];
      say.textContent = 'Move up and left, farther away. '.repeat(4);
      why.textContent = 'Any still pose that helps is captured too. '.repeat(5);
      const long = top();
      say.textContent = why.textContent = '';
      const none = top();
      say.textContent = was[0];
      why.textContent = was[1];
      return [long - was[2], none - was[2]];
    })()`),
    [0, 0],
  );
  // Picks a step by name.  The steps show beside the live view, one at a time.
  const step = (name) =>
    page.evaluate(`(() => {
      const button = [...document.querySelectorAll('.step-rail button')]
        .find((b) => b.firstChild.textContent.trim() === ${JSON.stringify(name)});
      if (!button) throw new Error('No step ' + ${JSON.stringify(name)});
      button.click();
      return true;
    })()`);
  await page.waitFor(
    `[...document.querySelectorAll('.calibrate-step button')].some((b) => b.textContent.trim() === 'Skip this outline' && !b.disabled)`,
    {what: "a target to skip"},
  );
  await page.waitFor(`document.querySelector('.uncertainty-ramp') !== null`, {
    what: "the uncertainty map",
  });
  // It can't be saved until there are 20 captures.  The fake camera doesn't show
  // enough different poses to get there by itself, so capture some more.
  await page.waitFor(
    `/Capture (the board|\\d+ more) first/.test(document.querySelector('session-buttons')?.textContent ?? '')`,
    {what: "why it can't be saved yet"},
  );
  await page.waitFor(
    `(async () => {
      const channel = 'name=/calibration&type=frc.vision.calibration.';
      const {message} = await (await fetch('/api/latest?' + channel + 'Status')).json();
      if (message.captures >= 20) return true;
      await fetch('/api/send?' + channel + 'Command', {
        method: 'POST',
        body: JSON.stringify({action: 'CAPTURE', session_id: message.session_id, camera: message.camera}),
      });
      await new Promise((resolve) => setTimeout(resolve, 400));
      throw new Error(message.captures + ' captures');
    })()`,
    {what: "20 captures", timeoutMs: 40000},
  );
  // The robot keeps track of the session's step, not the page.  So a second
  // page shows the same step, and picking a step there changes it here too.
  const railOn = `document.querySelector('.step-rail button.on')?.firstChild.textContent.trim()`;
  const second = await browser.open(`${origin}/vision/`);
  try {
    await second.waitFor(`document.querySelector('vision-app nav')`);
    await second.clickButton("Intrinsics");
    await second.waitFor(`${railOn} === 'Capture'`, {
      what: "the second page on Capture",
      timeoutMs: 10000,
    });
    await second.evaluate(`[...document.querySelectorAll('.step-rail button')]
      .find((b) => b.firstChild.textContent.trim() === 'Board').click()`);
    await page.waitFor(`${railOn} === 'Board'`, {
      what: "this page following to Board",
      timeoutMs: 10000,
    });
  } finally {
    await second.close();
  }
  await step("Result");
  assert.equal(
    await page.evaluate(`document.querySelector('.readout')`),
    null,
    "only the step chosen shows",
  );
  await screenshot("calibrating");
  // The calibration can still be saved after reloading on this step.  The
  // camera's ID is part of the session, and not only of the Camera step.
  await page.browser.send("Page.reload", {}, page.sessionId);
  await page.waitFor(
    `(async () => {
      const step = ${railOn};
      const save = document.querySelector('session-buttons .save');
      if (step === 'Result' && save?.disabled === false) return true;
      // This has timed out before, so say what the page and the robot have.
      const {message} = await (await fetch('/api/latest?name=/calibration&type=frc.vision.calibration.Status')).json();
      throw new Error(JSON.stringify({step, save: save?.outerHTML, status: message}));
    })()`,
    {what: "Save, on Result after a reload", timeoutMs: 20000},
  );
  // This step has no Next button, so the instructions must not mention one.
  assert.doesNotMatch(await page.text(".from-afar"), /Press Next/);
  // Change the robot's responses to have a split check with known results, to
  // check that the page draws it.
  await page.evaluate(`(() => {
    const real = window.fetch;
    window.fetch = async (url, options) => {
      const response = await real(url, options);
      if (String(url).includes('calibration.Status')) {
        const latest = await response.json();
        Object.assign(latest.message, {camera_has_flash: true, stored_camera_id: '26-00'});
        // Another session number, so the page fetches the Session through this.
        latest.message.session_sequence += 1000000;
        return new Response(JSON.stringify(latest), {status: 200});
      }
      if (!String(url).includes('calibration.Session')) return response;
      const latest = await response.json();
      const solve = latest.message.solve;
      if (solve) {
        solve.board_bend_mm = 0.4;
        solve.board_bend_terms_mm = [1.26, -0.88, -0.39];
        solve.board_stretch_mm = -0.41;
        solve.split_check = {
          captures: 96, splits: 10, grid_x: 24, grid_y: 16, mean_px: 0.28, worst_px: 0.46,
          bend_sigma_mm: 0.02, stretch_sigma_mm: 0.03,
          map_px: Array.from({length: 384}, (_, i) =>
            0.15 + 0.4 * (((i % 24) / 23 - 0.5) ** 2 + (Math.floor(i / 24) / 15 - 0.5) ** 2) * 2),
        };
      }
      return new Response(JSON.stringify(latest), {status: 200});
    };
  })()`);
  await page.waitFor(
    `/0\\.28 px/.test(document.querySelector('.calibrate-solve')?.textContent ?? '') &&
      /0\\.40 ± 0\\.02 mm. The corners are farther back/.test(
        document.querySelector('.calibrate-solve').textContent.replace(/\\s+/g, ' ')) &&
      document.querySelectorAll('.board-shape rect').length === 14 * 9`,
    {what: "how far off it could be, and the board's shape", timeoutMs: 20000},
  );
  // The buttons to save to the robot and to flash the camera are equally
  // prominent.
  await page.waitFor(
    `['save', 'flash'].every((c) => {
      const b = document.querySelector('session-buttons button.' + c);
      return b && b.classList.contains('primary') && !b.disabled;
    }) && /In the camera now: camera 26-00|In the camera now: .*26-00/.test(
      document.querySelector('session-buttons').textContent)`,
    {what: "Save and Flash, alike", timeoutMs: 20000},
  );
  await screenshot("calibrating-result");
  await page.evaluate(
    `document.querySelector('.board-shape').scrollIntoView({block: 'start'})`,
  );
  await screenshot("calibrating-board-shape");

  await step("Camera");
  // The Camera step shows the lens that was entered in Focus, and doesn't let
  // it be changed.  It is 3 mm at f/1.1 on the OV2311, and is in focus from
  // 0.68 m.
  const lens = await page.waitFor(
    `(() => {
      const text = document.querySelector('.lens-summary dl')?.textContent.replace(/\\s+/g, ' ');
      return /In focus/.test(text ?? '') ? text : null;
    })()`,
    {what: "the lens from Focus"},
  );
  assert.match(lens, /OV2311, 3 µm/);
  assert.match(lens, /Focal length ?3 mm/);
  assert.match(lens, /f-number ?1\.1/);
  assert.match(lens, /0\.68 m to ∞/);
  assert.equal(
    await page.evaluate(
      `document.querySelectorAll('.lens-summary input, .lens-summary select').length`,
    ),
    0,
  );
  await step("Capture");
  await page.waitFor(
    `/in focus\\s+0\\.7 m to\\s+∞/.test(document.querySelector('.readout')?.textContent ?? '')`,
    {what: "the live distance in focus"},
  );

  await step("Result");
  await page.waitFor(
    `[...document.querySelectorAll('button')].some((b) => b.textContent.trim() === 'Export the images' && !b.disabled)`,
    {what: "a solve, with its images to export", timeoutMs: 30000},
  );
  await page.clickButton("Export the images");
  const href = await page.waitFor(
    `(() => {
      const a = [...document.querySelectorAll('a[download]')]
        .find((a) => /Download \\d+ images/.test(a.textContent));
      return a ? a.getAttribute('href') : null;
    })()`,
    {what: "the download link", timeoutMs: 15000},
  );
  // Download the zip from robot_server, like the browser does.  Its directory
  // lists a PNG for each exported capture, and a note.  The last 22 bytes are
  // the zip's end of central directory record, which has the number of entries
  // at offset 10.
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

  // During the session, starter reports that calibration_server is running and
  // the detectors are stopped.
  await page.waitFor(
    `(async () => {
      const s = await ${STARTER_API};
      return s?.calibration_server === 'RUNNING' && s?.apriltag_detector0 === 'STOPPED';
    })()`,
    {what: "calibration_server running, the detectors not", timeoutMs: 20000},
  );

  // A new page opens on the session, and can't leave it without quitting.
  await page.close();
  page = await browser.open(`${origin}/vision/`);
  await page.waitFor(`document.querySelector('.calibrate-layout') !== null`, {
    what: "the session's Intrinsics tab",
  });
  await tab("Feeds");
  await page.waitFor(
    `/throws away your \\d+ captures/.test(document.querySelector('.leaving')?.textContent ?? '')`,
    {what: "the page to say what quitting loses"},
  );
  assert.equal(await page.text("nav button.active"), "Intrinsics");
  await page.clickButton("Keep going");
  // Quitting asks first, because there are captures to lose.
  await page.clickButton("Cancel");
  await page.waitFor(
    `/throws away your \\d+ captures/.test(document.querySelector('.quit-ask')?.textContent ?? '')`,
    {what: "the page to ask before quitting"},
  );
  await screenshot("calibrating-quit");
  await page.clickButton("Cancel anyway");
  await page.waitFor(
    `(async () => {
      const s = await ${STARTER_API};
      return s?.calibration_server === 'STOPPED' && s?.apriltag_detector0 === 'RUNNING';
    })()`,
    {what: "the detectors back", timeoutMs: 20000},
  );
  await page.waitFor(`document.querySelector('nav button.locked') === null`, {
    what: "every tab back",
  });
  await screenshot("cancelled");
});

// Returns the local address and port of each UDP socket the robot has open,
// sorted.  These are the ICE candidates of its WebRTC connections.
//
// /proc/<pid>/net/udp and udp6 list every UDP socket in the robot's network
// namespace, with its inode.  The links in /proc/<pid>/fd give the inodes of
// the robot's own sockets.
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

// Waits until the robot's UDP sockets haven't changed for a second, and returns
// them.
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

// Scripts that return the robot's name and the state of its constants, from the
// Settings tab.
const SETUP = {
  name: `document.querySelector('.setup-name')?.textContent.trim()`,
  constants: `document.querySelector('.setup-constants')?.textContent.trim()`,
};

/**
 * Changes the robot's name, and waits for the robot to restart with it.
 * `constants` is what the page should then say about its constants.
 */
async function nameRobot(name, constants) {
  await page.waitFor(`document.querySelector('#robot-name:not(:disabled)')`);
  await page.setInput("#robot-name", name);
  await page.waitFor(
    `document.querySelector('.setup-robot button.primary:not(:disabled)')`,
  );
  await page.clickButton("Save and restart");
  await page.waitFor(
    `${SETUP.name} === ${JSON.stringify(name)} &&
      ${SETUP.constants} === ${JSON.stringify(constants)} &&
      document.querySelector('#robot-name:not(:disabled)')`,
    {what: `the robot to restart as ${name}`, timeoutMs: 30000},
  );
}

test("a robot named without constants runs without calibrations", async () => {
  await tab("Settings");
  await page.waitFor(`${SETUP.name} === 'test'`, {what: "the robot's name"});
  assert.equal(await page.evaluate(SETUP.constants), "Checked in");
  assert.equal(
    await page.evaluate(`!!document.querySelector('#camera-model')`),
    false,
  );
  await screenshot("setup-checked-in");

  await nameRobot("new-bot", "Not checked in");
  assert.equal(
    JSON.parse(fs.readFileSync(path.join(stateDir, "robot_setup.json"), "utf8"))
      .robot_name,
    "new-bot",
  );
  // The cameras' USB IDs don't say which model they are, so the page asks.
  assert.ok(await page.evaluate(`!!document.querySelector('#camera-model')`));
  await screenshot("setup-new");
  await tab("Settings");
  await page.waitFor(
    `[...document.querySelectorAll('.camera-calibration')].filter((e) => !e.textContent.includes('No calibration')).length === 0`,
    {what: "no calibrations"},
  );
  await screenshot("settings-new");

  // The video plays without calibrations.
  await tab("Feeds");
  await page.waitFor(
    `[...document.querySelectorAll('video')].filter((v) => v.currentTime > 0)
      .length === 2`,
    {what: "both cameras' video", timeoutMs: 30000},
  );

  await tab("Settings");
  await nameRobot("test", "Checked in");
  await page.waitFor(
    `[...document.querySelectorAll('.camera-calibration')].filter((e) => !e.textContent.includes('No calibration')).length === 4`,
    {
      what: "the calibrations again",
    },
  );
});

test("a closed page's connections close, and their sockets with them", async () => {
  await page.close();
  page = null;
  const before = await settledUdpSockets();

  // One page has two connections, one to web_proxy and one to camera_streamer.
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

  // The browser keeps checking a connection's candidates until it closes.  The
  // robot must not keep listening after that, or use what it freed to answer.
  await page.close();
  page = null;
  assert.deepEqual(await settledUdpSockets(), before);
  assert.equal(robot.exitCode, null, "The robot died");
});

test("the page throws nothing", () => {
  // Ignore errors from connections that failed, since video can't start without
  // camera_streamer.
  const unexpected = browser.errors.filter(
    (e) => !/WebSocket|wss:|net::ERR|Failed to load resource/.test(e),
  );
  assert.deepEqual(unexpected, []);
});
