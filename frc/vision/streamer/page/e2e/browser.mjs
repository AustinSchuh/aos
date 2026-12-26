// Drives headless Chrome over the DevTools protocol, using Node's own
// WebSocket.  It can load a page, run scripts in it, and wait for what it
// shows.  That is all the test needs, so it doesn't use Cypress or Puppeteer.

import {spawn} from "node:child_process";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";

export class Browser {
  /**
   * Starts headless Chrome from `chromePath`.  `sysroot` is optional.  It is
   * the root of a Debian system to use the libraries and fonts from, for
   * machines that don't have them.
   */
  static async launch(chromePath, sysroot = null) {
    const profile = fs.mkdtempSync(path.join(os.tmpdir(), "chrome-"));
    const env = {...process.env};
    if (sysroot) {
      env.LD_LIBRARY_PATH = [
        path.join(sysroot, "usr/lib/x86_64-linux-gnu"),
        path.join(sysroot, "lib/x86_64-linux-gnu"),
        process.env.LD_LIBRARY_PATH,
      ]
        .filter(Boolean)
        .join(":");
      const fontsConf = path.join(profile, "fonts.conf");
      fs.writeFileSync(
        fontsConf,
        `<?xml version="1.0"?>
<!DOCTYPE fontconfig SYSTEM "fonts.dtd">
<fontconfig>
  <dir>${path.join(sysroot, "usr/share/fonts")}</dir>
  <cachedir>${path.join(profile, "fontconfig")}</cachedir>
</fontconfig>
`,
      );
      env.FONTCONFIG_FILE = fontsConf;
    }
    const chrome = spawn(
      chromePath,
      [
        "--headless=new",
        "--no-sandbox",
        "--disable-gpu",
        "--disable-dev-shm-usage",
        "--no-first-run",
        "--no-default-browser-check",
        // The simulated robot's certificate is self-signed.
        "--ignore-certificate-errors",
        // Let WebRTC connect to the robot on this machine.  A test machine may
        // have no network but loopback, which Chrome normally leaves out of
        // ICE.  Chrome also normally hides its addresses behind mDNS names,
        // which nothing here can resolve.
        "--allow-loopback-in-peer-connection",
        "--disable-features=WebRtcHideLocalIpsWithMdns",
        "--remote-debugging-port=0",
        `--user-data-dir=${profile}`,
        "--window-size=1280,900",
        "about:blank",
      ],
      {stdio: ["ignore", "ignore", "pipe"], env},
    );
    let log = "";
    // Chrome prints the DevTools URL to stderr once it is ready.
    const url = await new Promise((resolve, reject) => {
      const timeout = setTimeout(
        () => reject(new Error(`Chrome didn't start:\n${log}`)),
        30000,
      );
      chrome.stderr.on("data", (chunk) => {
        log += chunk;
        const match = /DevTools listening on (ws:\/\/\S+)/.exec(log);
        if (match) {
          clearTimeout(timeout);
          resolve(match[1]);
        }
      });
      chrome.on("exit", (code) => {
        clearTimeout(timeout);
        reject(new Error(`Chrome exited with ${code}:\n${log}`));
      });
    });
    const browser = new Browser(chrome, profile);
    await browser.connect(url);
    return browser;
  }

  constructor(chrome, profile) {
    this.chrome = chrome;
    this.profile = profile;
    this.nextId = 1;
    this.pending = new Map();
    /** Console errors and uncaught exceptions, from every page. */
    this.errors = [];
  }

  async connect(url) {
    this.socket = new WebSocket(url);
    await new Promise((resolve, reject) => {
      this.socket.onopen = resolve;
      this.socket.onerror = reject;
    });
    this.socket.onmessage = (event) => {
      const message = JSON.parse(event.data);
      if (message.id !== undefined) {
        const {resolve, reject} = this.pending.get(message.id);
        this.pending.delete(message.id);
        if (message.error) {
          reject(new Error(message.error.message));
        } else {
          resolve(message.result);
        }
      } else if (message.method === "Runtime.exceptionThrown") {
        this.errors.push(
          message.params.exceptionDetails.exception?.description ??
            message.params.exceptionDetails.text,
        );
      } else if (
        message.method === "Runtime.consoleAPICalled" &&
        message.params.type === "error"
      ) {
        this.errors.push(
          message.params.args.map((a) => a.value ?? a.description).join(" "),
        );
      }
    };
  }

  /**
   * Sends a DevTools command, and returns a promise for its result.
   * `sessionId` is the page it is for, or undefined for the whole browser.
   */
  send(method, params = {}, sessionId = undefined) {
    const id = this.nextId++;
    this.socket.send(JSON.stringify({id, method, params, sessionId}));
    return new Promise((resolve, reject) =>
      this.pending.set(id, {resolve, reject}),
    );
  }

  /** Opens a new tab, starts loading `url` in it, and returns its Page. */
  async open(url) {
    const {targetId} = await this.send("Target.createTarget", {
      url: "about:blank",
    });
    const {sessionId} = await this.send("Target.attachToTarget", {
      targetId,
      flatten: true,
    });
    const page = new Page(this, sessionId, targetId);
    await this.send("Runtime.enable", {}, sessionId);
    await this.send("Page.enable", {}, sessionId);
    // Bring the tab to the front, like a tab that someone is using.  A tab in
    // the background is hidden (document.visibilityState), and the vision page
    // stops its video then.
    await this.send("Page.bringToFront", {}, sessionId);
    await this.send("Page.navigate", {url}, sessionId);
    return page;
  }

  async close() {
    try {
      await this.send("Browser.close");
    } catch {
      // The connection can close before Chrome answers.  It is closing either
      // way.
    }
    this.socket.close();
    await new Promise((resolve) => {
      if (this.chrome.exitCode !== null) {
        resolve();
      } else {
        this.chrome.on("exit", resolve);
        setTimeout(() => this.chrome.kill("SIGKILL"), 5000);
      }
    });
    fs.rmSync(this.profile, {recursive: true, force: true});
  }
}

export class Page {
  constructor(browser, sessionId, targetId) {
    this.browser = browser;
    this.sessionId = sessionId;
    this.targetId = targetId;
  }

  /**
   * Runs `expression` in the page and returns its value.  If the value is a
   * promise, this waits for it.
   */
  async evaluate(expression) {
    const result = await this.browser.send(
      "Runtime.evaluate",
      {expression, awaitPromise: true, returnByValue: true},
      this.sessionId,
    );
    if (result.exceptionDetails) {
      throw new Error(
        `${expression}: ${result.exceptionDetails.exception?.description ?? result.exceptionDetails.text}`,
      );
    }
    return result.result.value;
  }

  /**
   * Runs `expression` in the page until its value is truthy, and returns that.
   * Throws an error that mentions `what` after `timeoutMs`.
   */
  async waitFor(expression, {timeoutMs = 10000, what = expression} = {}) {
    const deadline = Date.now() + timeoutMs;
    let last;
    for (;;) {
      try {
        // Elements can't be serialized, so return true for one.
        last = await this.evaluate(
          `(() => { const v = (${expression}); return v instanceof Node ? true : v; })()`,
        );
        if (last) {
          return last;
        }
      } catch (error) {
        last = error.message;
      }
      if (Date.now() > deadline) {
        throw new Error(`Timed out waiting for ${what}; last: ${last}`);
      }
      await new Promise((resolve) => setTimeout(resolve, 100));
    }
  }

  /** Returns the text of the first element matching `selector`, or null. */
  text(selector) {
    return this.evaluate(
      `document.querySelector(${JSON.stringify(selector)})?.textContent?.trim() ?? null`,
    );
  }

  /**
   * Waits for a button whose text is `label` to be there and enabled, and
   * clicks it.  The page disables its buttons while it sends a command, and
   * clicking a disabled button does nothing.
   */
  clickButton(label) {
    return this.clickEnabled(
      `[...document.querySelectorAll('button')]
        .find((b) => b.textContent.trim() === ${JSON.stringify(label)} && !b.disabled)`,
      `the button ${label}, enabled`,
    );
  }

  /**
   * Sets an input's value and fires `event` on it, like typing or dragging
   * does.
   */
  setInput(selector, value, event = "input") {
    return this.evaluate(`(() => {
      const input = document.querySelector(${JSON.stringify(selector)});
      if (!input) throw new Error('No input ' + ${JSON.stringify(selector)});
      input.value = ${JSON.stringify(String(value))};
      input.dispatchEvent(new Event(${JSON.stringify(event)}, {bubbles: true}));
      return true;
    })()`);
  }

  /** Waits for an element matching `selector` to be enabled, and clicks it. */
  click(selector) {
    return this.clickEnabled(
      `document.querySelector(${JSON.stringify(selector)})`,
      `${selector}, enabled`,
    );
  }

  /**
   * Waits for `element`, an expression that finds an element, to return one
   * that is enabled, and clicks it.  It is checked and clicked in one script,
   * so the page can't disable it in between.
   */
  clickEnabled(element, what) {
    return this.waitFor(
      `(() => {
        const element = ${element};
        if (!element || element.disabled) return false;
        element.click();
        return true;
      })()`,
      {what},
    );
  }

  /** Returns a PNG of the page, as a Buffer. */
  async screenshot() {
    const {data} = await this.browser.send(
      "Page.captureScreenshot",
      {format: "png"},
      this.sessionId,
    );
    return Buffer.from(data, "base64");
  }

  close() {
    return this.browser.send("Target.closeTarget", {targetId: this.targetId});
  }
}
