// The robot's logs: lists them, downloads the ones picked (on a laptop), converts them to
// MCAP, and opens them in the Foxglove desktop app.  Talks only to the server it came from,
// through /logs (aos/network/robot_server/logs.rs).
'use strict';

/* global activity, addTagButton, allianceChips, batteryPreview, commentsButton, commentsPreview,
   dismissedKeys, eventsOf, filtering, followProgress, groupHeading, groupLogs, happenedIn, jobLine,
   logHeading, logTitle, logTroubleTags, matchesOf, matchShort, mergeIssues, onSave, quietIssues,
   renderComments, renderCompare, renderFilters, renderReady, setDismissed, setUpComments, setUpTips,
   startText, stopUsing, tagChips, tagElement, timeline, troubleTags, updateActivity, wanted */

const POLL_MS = 2000;
// Foxglove opens this long before the match starts, so the lead-up is on screen.
const LEAD_SECONDS = 5;

const state = {
  mode: null,
  info: null,
  logs: [],
  robot: null,
  jobs: [],
  // What became of each log the robot should have.
  expected: [],
  // Whether the robot will log the next match, or null if it can't be asked.
  ready: null,
  selected: new Set(),
  // Which lists of what went wrong are open.
  open: new Set(),
  // How the matches are compared: a column, and whether the most comes first.
  sort: {column: 0, down: false},
};

const $ = (id) => document.getElementById(id);

/** An element with `props` set and `children` appended; strings become text. */
function el(tag, props = {}, ...children) {
  const node = document.createElement(tag);
  for (const [key, value] of Object.entries(props)) {
    if (key === 'class') node.className = value;
    else if (key.startsWith('on')) node.addEventListener(key.slice(2), value);
    else if (value === true) node.setAttribute(key, '');
    else if (value !== false && value !== null && value !== undefined)
      node.setAttribute(key, value);
  }
  for (const child of children.flat(Infinity)) {
    if (child === null || child === undefined || child === false) continue;
    node.append(
      typeof child === 'string' ? document.createTextNode(child) : child,
    );
  }
  return node;
}

async function api(path, options = {}) {
  const response = await fetch(path, {cache: 'no-store', ...options});
  const text = await response.text();
  let body = null;
  try {
    body = text ? JSON.parse(text) : null;
  } catch {
    body = {error: text};
  }
  if (!response.ok)
    throw new Error((body && body.error) || `${response.status} for ${path}`);
  return body;
}

function showError(message) {
  $('error').hidden = !message;
  $('error').textContent = message || '';
}

function bytes(n) {
  if (n === null || n === undefined) return '';
  const units = ['B', 'KB', 'MB', 'GB', 'TB'];
  let value = n;
  let unit = 0;
  while (value >= 1000 && unit < units.length - 1) {
    value /= 1000;
    unit++;
  }
  return `${value.toFixed(value < 10 && unit > 0 ? 1 : 0)} ${units[unit]}`;
}

/**
 * The Foxglove desktop app's link to open `mcap`, at `time` if given.  log_to_mcap stamps
 * messages with the robot's monotonic clock, which the summary's foxglove_time is in.
 */
function foxgloveLink(mcap, time) {
  const url = `${location.origin}/logs/mcap/${encodeURIComponent(mcap)}`;
  let link = `foxglove://open?ds=remote-file&ds.url=${encodeURIComponent(url)}`;
  if (time) link += `&time=${encodeURIComponent(time)}`;
  return link;
}

/** Just before `match` starts: auto if it ran, else when the field said which match. */
function matchTime(match) {
  const start = match.auto_start || match.start;
  if (!start || typeof start.monotonic_sec !== 'number') return null;
  return new Date(
    Math.max(0, start.monotonic_sec - LEAD_SECONDS) * 1000,
  ).toISOString();
}

/** The live Foxglove link: the robot's Foxglove server, through robot_server. */
function liveLink() {
  let robot =
    state.mode === 'robot' ? location.origin : state.info && state.info.robot;
  if (!robot) return null;
  const ws = robot.replace(/^https:/, 'wss:').replace(/^http:/, 'ws:');
  return `foxglove://open?ds=foxglove-websocket&ds.url=${encodeURIComponent(`${ws}/foxglove`)}`;
}

// ---------------------------------------------------------------------------------------
// What went wrong.

/** Conversions and downloads that failed, until they're retried or dismissed. */
function renderProblems() {
  const failed = state.jobs.filter((job) => job.state === 'failed');
  $('problems-section').hidden = failed.length === 0;
  $('problems').replaceChildren(
    ...failed.map((job) =>
      el(
        'div',
        {class: 'problem'},
        el('span', {class: 'log-name'}, job.log),
        el(
          'span',
          {class: 'problem-text error'},
          `${job.kind === 'pull' ? 'Download' : 'Conversion'} failed: ${job.error}`,
        ),
        el('button', {type: 'button', onclick: () => retry(job)}, 'Retry'),
        el(
          'button',
          {type: 'button', onclick: () => cancelJob(job.id)},
          'Dismiss',
        ),
      ),
    ),
  );
}

function retry(job) {
  if (job.kind === 'pull') return pull([job.log]);
  return convert(
    job.log,
    job.channels.length > 0 ? {channels: job.channels} : {preset: job.preset},
  );
}

/** What's wrong with an expected log, or null if nothing is. */
function expectedProblem(entry) {
  if (entry.state === 'never_started') {
    const free =
      entry.free_bytes === null || entry.free_bytes === undefined
        ? ''
        : ` ${bytes(entry.free_bytes)} was free.`;
    return `The robot was enabled, but nothing was logging.${free}`;
  }
  if (entry.state === 'cut_off') {
    return 'The logger crashed or the robot lost power, so the end may be missing.';
  }
  if (entry.state === 'files_missing') {
    if (!entry.here) return 'It was finished, but is no longer on the robot.';
    const count = entry.missing.length;
    return `${count} of its files ${count === 1 ? 'is' : 'are'} missing or cut short: ${entry.missing.slice(0, 5).join(', ')}${count > 5 ? '…' : ''}`;
  }
  return null;
}

/** "Qual 12 · test", for a log that never started. */
function expectedMatch(match) {
  const kinds = {
    kPractice: 'Practice',
    kQualification: 'Qual',
    kElimination: 'Elim',
  };
  if (!match || !kinds[match.match_type]) return '';
  return [`${kinds[match.match_type]} ${match.match_number}`, match.event_name]
    .filter(Boolean)
    .join(' · ');
}

/** What's wrong with an expected log as an issue, or null: see `issuesOf`. */
function expectedIssue(entry) {
  const kind = {
    never_started: {tag: 'MISSING', level: 'bad', group: 'missing'},
    files_missing: {
      tag: entry.here ? 'FILES MISSING' : 'MISSING',
      level: 'bad',
      group: 'missing',
    },
    cut_off: {tag: 'CUT OFF', level: 'warn', group: 'cut_off'},
  }[entry.state];
  if (!kind) return null;
  const log = robotLogs().find((other) => other.name === entry.name);
  return {
    ...kind,
    key: `${entry.name} ${entry.state}`,
    title: log ? logTitle(log) : expectedMatch(entry.match),
    name: entry.name,
    text: expectedProblem(entry),
    // The robot can forget one that isn't there.
    forget: state.mode === 'robot' && !entry.here,
  };
}

/** The robot's logs, from the robot or a laptop connected to it. */
function robotLogs() {
  if (state.mode === 'robot') return state.logs;
  if (state.robot && state.robot.connected) return state.robot.logs || [];
  return (state.lastRobot && state.lastRobot.logs) || [];
}

/**
 * What a laptop last heard from the robot, so what's wrong is still said with the robot off.
 * Kept in this browser, and only what `renderExpected` needs.
 */
function rememberRobot() {
  const {robot} = state;
  if (robot.connected) {
    const report = {
      robot: robot.robot,
      expected: robot.expected || [],
      logs: (robot.logs || []).map((log) => ({
        name: log.name,
        quiet: log.quiet,
        match: matchesOf(log)[0] || null,
      })),
    };
    const text = JSON.stringify(report);
    if (text === state.lastRobotText) {
      state.lastRobot.time = Date.now();
    } else {
      state.lastRobotText = text;
      state.lastRobot = {...report, time: Date.now()};
    }
    try {
      localStorage.setItem('logs.lastRobot', JSON.stringify(state.lastRobot));
    } catch {
      // Then it's only remembered until the page is closed.
    }
  } else if (!state.lastRobot) {
    try {
      const last = JSON.parse(localStorage.getItem('logs.lastRobot'));
      // Not another robot's.
      if (last && last.robot === robot.robot) state.lastRobot = last;
    } catch {
      // Nothing to go by.
    }
  }
}

/** Everything wrong with the log called `name`, for tags on it. */
function issuesOf(name) {
  const entry = state.expected.find((entry) => entry.name === name);
  const log = robotLogs().find((other) => other.name === name);
  return [entry && expectedIssue(entry), ...(log ? quietIssues(log) : [])].filter(
    Boolean,
  );
}

/** Whether the robot has every log it should, and all of each: an alert if not. */
function renderExpected() {
  const closed = state.expected.filter((entry) => entry.state !== 'writing');
  const all = [
    ...closed.map(expectedIssue).filter(Boolean),
    ...robotLogs().flatMap(quietIssues),
  ];
  const dismissed = dismissedKeys();
  const issues = all.filter((issue) => !dismissed.has(issue.key));
  const bad = issues.filter((issue) => issue.level === 'bad');
  const section = $('expected-section');
  section.hidden = closed.length === 0 && all.length === 0;
  section.className =
    bad.length > 0 ? 'alert' : issues.length > 0 ? 'alert warn' : '';
  section.querySelector('p').hidden = issues.length === 0;

  const logs = (group, what) => {
    const n = new Set(
      issues.filter((issue) => issue.group === group).map((issue) => issue.name),
    ).size;
    return n > 0 ? `${n} log${n === 1 ? '' : 's'} ${what}` : null;
  };
  $('expected-heading').textContent =
    [
      logs('missing', 'missing'),
      logs('camera', 'without a camera'),
      logs('cut_off', 'cut off'),
      logs('other', 'with less than usual'),
    ]
      .filter(Boolean)
      .join(', ') || 'Expected logs';
  const finished = closed.filter((entry) => entry.state === 'finished').length;
  $('expected-count').textContent =
    `${finished === closed.length ? '✓ ' : ''}${finished} of ${closed.length} finished`;
  const offline =
    state.mode === 'laptop' && !state.robot.connected && state.lastRobot;
  if (offline) {
    const when = new Date(state.lastRobot.time).toLocaleString([], {
      dateStyle: 'medium',
      timeStyle: 'short',
    });
    $('expected-count').textContent += ` when the robot was last connected, ${when}`;
  }
  const hidden = all.length - issues.length;
  $('show-dismissed').hidden = hidden === 0;
  $('show-dismissed').textContent = `Show ${hidden} dismissed`;

  // In sight however far down the page is.
  const summary = [logs('missing', 'missing'), logs('camera', 'without a camera')]
    .filter(Boolean)
    .join(', ');
  $('missing').hidden = !summary;
  $('missing').textContent = summary;
  document.title = summary ? `(${summary}) Robot logs` : 'Robot logs';

  // The worst first.
  $('expected').replaceChildren(
    ...mergeIssues([
      ...bad,
      ...issues.filter((issue) => !bad.includes(issue)),
    ]).map((issue) =>
      el(
        'div',
        {class: 'problem'},
        tagElement({...issue, text: ''}),
        issue.title ? el('strong', {}, issue.title) : null,
        el(
          'span',
          {class: 'problem-text'},
          issue.text,
          el('div', {class: 'log-file muted'}, issue.name),
        ),
        // A laptop only shows what the robot expects.
        issue.source && state.mode === 'robot'
          ? el(
              'button',
              {type: 'button', onclick: () => stopUsing(issue)},
              'Not used any more',
            )
          : null,
        el(
          'button',
          {
            type: 'button',
            onclick: () =>
              issue.forget
                ? forgetExpected(issue.name)
                : setDismissed([
                    ...dismissedKeys(),
                    ...issue.all.map((each) => each.key),
                  ]),
          },
          'Dismiss',
        ),
      ),
    ),
  );
}

async function forgetExpected(name) {
  try {
    await api(`/logs/expected/${encodeURIComponent(name)}`, {method: 'DELETE'});
    showError('');
  } catch (error) {
    showError(`Couldn't dismiss ${name}: ${error.message}`);
  }
  refresh();
}

// ---------------------------------------------------------------------------------------
// The robot's logs, on a laptop.

function renderRobot() {
  const section = $('robot-section');
  section.hidden = state.mode !== 'laptop';
  if (section.hidden) return;
  const robot = state.robot;
  const status = $('status');
  if (!robot || !robot.connected) {
    status.className = 'status';
    $('status-text').textContent =
      `Robot offline (${(state.info && state.info.robot) || ''})`;
  } else {
    status.className = 'status ok';
    $('status-text').textContent = `Robot connected: ${robot.robot}`;
  }
  const body = $('robot-logs');
  body.replaceChildren();
  const logs = (robot && robot.logs) || [];
  for (const name of [...state.selected]) {
    if (!logs.some((log) => log.name === name && !log.on_laptop))
      state.selected.delete(name);
  }
  const shown = logs.filter(wanted);
  // What's picked is what's in sight.
  for (const name of [...state.selected]) {
    if (!shown.some((log) => log.name === name)) state.selected.delete(name);
  }
  if (shown.length === 0) {
    body.append(
      el(
        'tr',
        {},
        el(
          'td',
          {colspan: 5, class: 'muted'},
          robot && robot.connected
            ? logs.length > 0
              ? 'None of the robot\'s logs match.'
              : 'The robot has no logs.'
            : (robot && robot.error) || 'Not connected.',
        ),
      ),
    );
  }
  const groups = groupLogs(shown);
  const rows = groups.flatMap((group) => [group, ...group.logs]);
  for (const log of rows) {
    if (log.logs) {
      body.append(
        el(
          'tr',
          {class: 'group'},
          el('th', {colspan: 5, scope: 'rowgroup'}, groupHeading(log, pullAll(log.logs))),
        ),
      );
      continue;
    }
    const pulling = log.pulls && log.pulls.length > 0;
    const box = el('input', {
      type: 'checkbox',
      checked: state.selected.has(log.name),
      disabled: log.on_laptop || pulling,
      onchange: (event) => {
        if (event.target.checked) state.selected.add(log.name);
        else state.selected.delete(log.name);
        showSelected();
      },
    });
    let where = null;
    if (log.on_laptop) where = el('span', {class: 'badge'}, 'on laptop');
    else if (log.outdated)
      where = el(
        'span',
        {
          class: 'badge live',
          title: 'The robot has more of this log. Download it again for the rest.',
        },
        'incomplete on laptop',
      );
    if (pulling) where = jobLine(log.pulls[0]);
    const issues = issuesOf(log.name);
    const level = ['bad', 'warn'].find((each) =>
      issues.some((issue) => issue.level === each),
    );
    // What went wrong in it is known once it's converted, here or there.
    const here = state.logs.find((other) => other.name === log.name);
    const read = here && here.summary ? here : log;
    body.append(
      el(
        'tr',
        {class: level || ''},
        el('td', {}, box),
        el(
          'td',
          {},
          logHeading(
            {...log, summary: read.summary},
            log.current
              ? el('span', {class: 'badge live'}, 'being written')
              : null,
            issues.map(tagElement),
            logTroubleTags(read),
            // Someone's own, from either copy.
            tagChips(log, here),
          ),
        ),
        el(
          'td',
          {},
          happenedIn(read).length === 1 ? batteryPreview(happenedIn(read)[0]) : null,
        ),
        el('td', {class: 'short'}, bytes(log.size)),
        el('td', {class: 'short'}, where),
      ),
    );
  }
  showSelected();
}

function showSelected() {
  const count = state.selected.size;
  $('pull-selected').disabled = count === 0;
  $('pull-selected').textContent =
    count > 0 ? `Download ${count} selected` : 'Download selected';
}

function pullSelected() {
  const names = [...state.selected];
  state.selected.clear();
  return pull(names);
}

async function pull(names) {
  try {
    for (const name of names) {
      await api(`/logs/robot/${encodeURIComponent(name)}/pull`, {
        method: 'POST',
      });
    }
    showError('');
  } catch (error) {
    showError(`Couldn't start the download: ${error.message}`);
  }
  refresh();
}

// ---------------------------------------------------------------------------------------
// The logs here.

function renderLogs() {
  $('local-heading').textContent =
    state.mode === 'laptop' ? 'On this laptop' : 'On the robot';
  const container = $('logs');
  container.replaceChildren();
  $('no-logs').hidden = state.logs.length > 0;
  if (state.mode === 'laptop') {
    $('no-logs').textContent =
      'No logs on this laptop yet. Pick some from the robot above.';
  }
  const shown = state.logs.filter(wanted);
  $('no-matches').hidden = shown.length > 0 || !filtering();
  for (const group of groupLogs(shown)) {
    container.append(groupHeading(group), ...group.logs.map(renderLog));
  }
}

/** Downloads all of `logs`, those of an event's day, that aren't here yet. */
function pullAll(logs) {
  const missing = logs.filter(
    (log) => !log.on_laptop && !log.current && !(log.pulls && log.pulls.length > 0),
  );
  if (logs.every((log) => log.on_laptop)) {
    return el('span', {class: 'muted'}, '✓ All on this laptop');
  }
  if (missing.length === 0) return null;
  const size = missing.reduce((sum, log) => sum + log.size, 0);
  return el(
    'button',
    {type: 'button', onclick: () => pull(missing.map((log) => log.name))},
    `${missing.length < logs.length ? 'Download the other' : 'Download all'} ${missing.length} (${bytes(size)})`,
  );
}

function renderLog(log) {
  const summary = log.summary;
  const main = (log.mcaps || []).find(
    (mcap) => mcap.name === `${log.name}.mcap`,
  );
  const others = (log.mcaps || []).filter((mcap) => mcap !== main);
  const converting = (log.jobs || []).filter((job) => job.kind === 'convert');

  const facts = [];
  if ((main && main.stale) || log.summary_stale) {
    facts.push(
      el(
        'span',
        {class: 'bad'},
        log.current
          ? 'Converted while being written: later matches are missing'
          : 'Converted before the log was all here: convert it again',
      ),
    );
  }
  if (summary) {
    if (summary.min_battery_voltage) {
      const volts = summary.min_battery_voltage.volts;
      facts.push(
        el(
          'span',
          {class: volts < 7 ? 'bad' : ''},
          `Lowest battery ${volts.toFixed(1)} V`,
        ),
      );
    }
    if (summary.min_battery_voltage && !summary.has_battery) {
      facts.push(el('span', {}, 'Convert it again for a graph of the battery'));
    }
    // Otherwise the timeline says.
    const untimed = happenedIn(log).length === 0;
    if (untimed) {
      for (const [count, what] of [
        [summary.error_count, 'error message'],
        [summary.fault_count, 'fault'],
      ]) {
        facts.push(
          el(
            'span',
            {class: count ? 'bad' : ''},
            `${count} ${what}${count === 1 ? '' : 's'}`,
          ),
        );
      }
    }
  } else if (converting.length === 0) {
    facts.push(el('span', {}, 'Not converted yet'));
  }

  const matches =
    summary && summary.matches && summary.matches.length > 0
      ? el(
          'div',
          {class: 'matches'},
          summary.matches.map((match, index) =>
            el(
              'div',
              {class: 'match'},
              summary.matches.length > 1
                ? el('span', {class: 'match-label'}, matchShort(match))
                : null,
              // A log of one match has them in its heading.
              summary.matches.length > 1 ? troubleTags(match.happened) : null,
              main
                ? el(
                    'a',
                    {
                      class: 'button primary',
                      href: foxgloveLink(main.name, matchTime(match)),
                    },
                    'Open in Foxglove',
                  )
                : null,
              match.happened
                ? timeline(
                    log,
                    match.happened,
                    `${log.name} ${index}`,
                    main ? main.name : null,
                  )
                : null,
            ),
          ),
        )
      : summary && summary.run
        ? timeline(log, summary.run, log.name, main ? main.name : null)
        : null;
  const hasMatches = Boolean(
    summary && summary.matches && summary.matches.length > 0,
  );

  const canConvert = !log.current || state.mode === 'robot';
  const robotEnabled =
    state.mode === 'robot' && state.info && state.info.enabled;

  const actions = el(
    'div',
    {class: 'actions'},
    main && !hasMatches
      ? el(
          'a',
          {class: 'button primary', href: foxgloveLink(main.name)},
          'Open in Foxglove',
        )
      : null,
    main
      ? el(
          'a',
          {
            class: 'button',
            href: `/logs/mcap/${encodeURIComponent(main.name)}?save=1`,
            download: main.name,
            onclick: onSave(main.name),
          },
          `Download MCAP (${bytes(main.size)})`,
        )
      : null,
    others.map((mcap) =>
      el(
        'a',
        {class: 'button', href: foxgloveLink(mcap.name), title: mcap.name},
        `Open ${mcap.name.slice(log.name.length + 1, -'.mcap'.length)}${mcap.stale ? ' (out of date)' : ''}`,
      ),
    ),
    el(
      'a',
      {
        class: 'button',
        href: `/logs/${encodeURIComponent(log.name)}/download`,
        onclick: onSave(`${log.name}.tar`),
      },
      `Download raw (${bytes(log.size)})`,
    ),
    canConvert
      ? el(
          'button',
          {
            type: 'button',
            disabled: robotEnabled,
            title: robotEnabled ? 'The robot is enabled' : '',
            onclick: () => convert(log.name, {preset: 'all'}),
          },
          state.mode === 'robot' ? 'Convert on robot' : 'Convert',
        )
      : null,
    commentsButton(log),
    el(
      'button',
      {
        type: 'button',
        class: 'danger',
        disabled: log.current,
        onclick: () => deleteLog(log),
      },
      'Delete',
    ),
  );

  // On a laptop, files the robot is missing can be here.  The rest is in both copies.
  const robots = issuesOf(log.name).filter(
    (issue) => state.mode === 'robot' || issue.group !== 'missing',
  );
  const issues = [
    ...robots,
    // The robot knows better, if it has this log: it's told what isn't used.
    ...(robotLogs().some((other) => other.name === log.name)
      ? []
      : quietIssues(log)),
  ];
  const level = ['bad', 'warn'].find((each) =>
    issues.some((issue) => issue.level === each),
  );

  return el(
    'div',
    {class: `log ${level || ''}`},
    logHeading(
      log,
      log.current ? el('span', {class: 'badge live'}, 'being written') : null,
      issues.map(tagElement),
      logTroubleTags(log),
      tagChips(log),
      addTagButton(log),
    ),
    el('div', {class: 'facts'}, facts),
    commentsPreview(log),
    matches,
    actions,
    (log.jobs || []).map(jobLine),
  );
}

async function convert(name, request) {
  try {
    const job = await api(`/logs/${encodeURIComponent(name)}/convert`, {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(request),
    });
    activity.asked.add(job.id);
    showError('');
  } catch (error) {
    showError(`Couldn't convert ${name}: ${error.message}`);
  }
  refresh();
}

async function deleteLog(log) {
  const {name} = log;
  const where = state.mode === 'laptop' ? 'this laptop' : 'the robot';
  const what = `${logTitle(log)} (${name})`;
  if (!confirm(`Delete ${what} from ${where}? This can't be undone.`)) return;
  try {
    await api(`/logs/${encodeURIComponent(name)}`, {method: 'DELETE'});
    showError('');
  } catch (error) {
    showError(`Couldn't delete ${name}: ${error.message}`);
  }
  refresh();
}

async function cancelJob(id) {
  try {
    await api(`/logs/jobs/${id}`, {method: 'DELETE'});
  } catch (error) {
    showError(`Couldn't cancel: ${error.message}`);
  }
  refresh();
}

// ---------------------------------------------------------------------------------------

let drawn = '';

/** Draws everything, if it's changed or `anyway`. */
function render(anyway) {
  // Don't redraw under an open dialog.
  updateActivity();
  if ($('tags-dialog').open) return;
  renderReady();
  renderComments();
  // Drawing again would take what's under the mouse away.
  const {mode, info, logs, robot, jobs, expected} = state;
  const ready = null;
  const now = JSON.stringify(
    {
      mode,
      logs,
      robot: robot && {...robot, ready},
      jobs,
      expected,
      enabled: info && info.enabled,
    },
    // `updateActivity` shows these.
    (key, value) =>
      ['done_bytes', 'total_bytes', 'phase'].includes(key) ? undefined : value,
  );
  if (!anyway && now === drawn) return;
  drawn = now;
  $('tip').hidden = true;
  renderFilters();
  renderProblems();
  renderExpected();
  renderRobot();
  renderCompare();
  renderLogs();
}

async function refresh() {
  try {
    const [info, list, jobs] = await Promise.all([
      api('/logs/info'),
      api('/logs'),
      api('/logs/jobs'),
    ]);
    state.jobs = jobs.jobs || [];
    state.expected = list.expected || [];
    state.info = info;
    state.mode = info.mode;
    state.logs = list.logs || [];
    if (state.mode === 'laptop') {
      state.robot = await api('/logs/robot').catch((error) => ({
        connected: false,
        robot: info.robot,
        error: error.message,
      }));
      rememberRobot();
      state.expected =
        (state.robot.connected ? state.robot : state.lastRobot || {}).expected ||
        [];
      state.ready = state.robot.ready || null;
    } else {
      state.ready = await api('/logs/ready').catch(() => null);
      const status = $('status');
      status.className = info.enabled ? 'status warn' : 'status ok';
      $('status-text').textContent = info.enabled
        ? 'Robot enabled: converting waits'
        : 'Robot disabled';
    }
    // The robot's is in whether it's ready.
    $('free').textContent =
      info.free_bytes && state.mode === 'laptop'
        ? `${bytes(info.free_bytes)} free on this laptop`
        : '';
    const live = liveLink();
    $('live').hidden = !live;
    if (live) $('live').href = live;
    render(false);
    if ($('error').textContent.startsWith('Lost the server')) showError('');
  } catch (error) {
    $('status').className = 'status';
    $('status-text').textContent = 'Not connected';
    showError(`Lost the server: ${error.message}`);
  }
}

async function start() {
  $('pull-selected').addEventListener('click', pullSelected);
  $('search').addEventListener('input', () => render(true));
  $('event-filter').addEventListener('change', () => render(true));
  $('show-dismissed').addEventListener('click', () => setDismissed([]));
  setUpTips();
  setUpComments();
  await refresh();
  followProgress();
  setInterval(() => {
    if (!document.hidden) refresh();
  }, POLL_MS);
}

start();
