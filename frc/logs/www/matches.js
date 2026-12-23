// What the log page (logs.js) shows about matches: which match each log is of, whether the
// robot will log the next one, a timeline of what went wrong in each, and all the
// matches side by side.
'use strict';

/* global $, api, commentPins, commentText, el, tagChips, tagsOf, foxgloveLink, issuesOf, LEAD_SECONDS, refresh, render, robotLogs, showError,
   startComment, state */

const MATCH_KINDS = {
  practice: 'Practice',
  qualification: 'Qual',
  elimination: 'Elim',
  // As JoystickState has them, for logs that never started.
  kPractice: 'Practice',
  kQualification: 'Qual',
  kElimination: 'Elim',
};

// What went wrong, worst first: how it's marked, and what one and several are called.
const EVENT_KINDS = {
  critical: {mark: '✕', one: 'critical error', many: 'critical errors'},
  brownout: {mark: '↯', one: 'brownout', many: 'brownouts'},
  error: {mark: '!', one: 'error', many: 'errors'},
  fault: {mark: 'f', one: 'fault', many: 'faults'},
};

// A robot whose clock is further than this from this computer's has the wrong time.
const CLOCK_SECONDS = 120;
// Marks nearer than this share of a timeline are drawn as one.
const CLUSTER = 0.025;

// ---------------------------------------------------------------------------------------
// Which match.

/** "Qual 12", or "Match 12" if its kind isn't known. */
function matchShort(match) {
  const replay = match.replay_number > 1 ? ` replay ${match.replay_number}` : '';
  return `${MATCH_KINDS[match.match_type] || 'Match'} ${match.match_number}${replay}`;
}

/** The matches in `log`: from its summary, or else its name. */
function matchesOf(log) {
  const found = (log.summary && log.summary.matches) || [];
  if (found.length > 0) return found;
  return log.match ? [log.match] : [];
}

/** What people call `log`: its matches, or that it's of none. */
function logTitle(log) {
  const names = [...new Set(matchesOf(log).map(matchShort))];
  return names.join(', ') || 'No match';
}

function eventsOf(log) {
  return [
    ...new Set(
      matchesOf(log)
        .map((match) => match.event_name)
        .filter(Boolean),
    ),
  ];
}

/** "Red" or "Blue", as a chip. */
function allianceChips(log) {
  const alliances = new Set(matchesOf(log).map((match) => match.alliance));
  return ['red', 'blue']
    .filter((alliance) => alliances.has(alliance))
    .map((alliance) =>
      el(
        'span',
        {class: `alliance ${alliance}`},
        alliance[0].toUpperCase() + alliance.slice(1),
      ),
    );
}

/** When `log` started, in milliseconds, or null if the robot didn't know. */
function startOf(log) {
  const summary = log.summary && log.summary.start;
  for (const text of [log.started, summary && summary.realtime]) {
    const time = Date.parse(text || '');
    if (!Number.isNaN(time) && new Date(time).getFullYear() >= 2020) return time;
  }
  return null;
}

/** "Mar 14, 2:14 PM", or nothing. */
function startText(log) {
  const time = startOf(log);
  if (time === null) return '';
  return new Date(time).toLocaleString([], {
    month: 'short',
    day: 'numeric',
    hour: 'numeric',
    minute: '2-digit',
  });
}

/** The heading of a log: its match first, and its folder's name small. */
function logHeading(log, ...tags) {
  return el(
    'div',
    {class: 'log-head'},
    el('span', {class: 'log-title'}, logTitle(log)),
    allianceChips(log),
    eventsOf(log).map((event) => el('span', {}, event)),
    el('span', {class: 'muted'}, startText(log)),
    tags,
    el('span', {class: 'log-file muted'}, log.name),
  );
}

/** The day `log` started, or null. */
function dayOf(log) {
  const time = startOf(log);
  return time === null ? null : new Date(time).toDateString();
}

/**
 * `logs` by event and day, in the order they come.  One that's of no match, from testing between
 * them, goes with the only event there was that day.
 */
function groupLogs(logs) {
  const events = new Map();
  for (const log of [...state.logs, ...robotLogs()]) {
    const day = dayOf(log);
    if (!events.has(day)) events.set(day, new Set());
    eventsOf(log).forEach((event) => events.get(day).add(event));
  }
  const groups = new Map();
  for (const log of logs) {
    const day = dayOf(log);
    const [own] = eventsOf(log);
    const others = [...((day !== null && events.get(day)) || [])];
    const event = own || (others.length === 1 ? others[0] : null);
    const key = JSON.stringify([event, day]);
    if (!groups.has(key)) groups.set(key, {event, day, logs: []});
    groups.get(key).logs.push(log);
  }
  return [...groups.values()];
}

/** "sim · Saturday, Mar 14", how many logs and how many went wrong, then `action`. */
function groupHeading({event, day, logs}, action = null) {
  const date = day
    ? new Date(day).toLocaleDateString([], {
        weekday: 'long',
        month: 'short',
        day: 'numeric',
      })
    : 'Unknown day';
  const wrong = logs.filter((log) => {
    const here = state.logs.find((other) => other.name === log.name);
    return (
      issuesOf(log.name).length > 0 || logTroubleTags(here || log).length > 0
    );
  }).length;
  return el(
    'div',
    {class: 'group-head'},
    el('strong', {}, `${event || 'No event'} · ${date}`),
    el(
      'span',
      {class: 'muted'},
      `${logs.length} ${logs.length === 1 ? 'log' : 'logs'}${wrong > 0 ? `, ${wrong} with problems` : ''}`,
    ),
    action,
  );
}

// ---------------------------------------------------------------------------------------
// Finding a log.

/** Whether the search box and the event menu let `log` through. */
function wanted(log) {
  const event = $('event-filter').value;
  if (event && !eventsOf(log).includes(event)) return false;
  const local = state.logs.find((other) => other.name === log.name);
  const text = [
    log.name,
    logTitle(log),
    ...matchesOf(log).map((match) => match.alliance),
    ...eventsOf(log),
    startText(log),
    ...tagsOf(log, local),
    ...commentText(local || log),
  ]
    .join(' ')
    .toLowerCase();
  // A match is one thing to find: "qual 11" isn't a qual at 11:25.
  const words =
    $('search')
      .value.toLowerCase()
      .replace(/\s+/g, ' ')
      .match(/\b(?:practice|qual|elim|match) \d+|\S+/g) || [];
  return words.every((word) => text.includes(word));
}

function filtering() {
  return $('search').value.trim() !== '' || $('event-filter').value !== '';
}

/** Offers every event there's a log from. */
function renderFilters() {
  const logs = [...state.logs, ...((state.robot && state.robot.logs) || [])];
  $('filters').hidden = logs.length === 0;
  const events = [...new Set(logs.flatMap(eventsOf))].sort();
  const menu = $('event-filter');
  const options = ['', ...events];
  if ([...menu.options].map((o) => o.value).join('\n') !== options.join('\n')) {
    const chosen = menu.value;
    menu.replaceChildren(
      ...options.map((event) =>
        el('option', {value: event}, event || 'All events'),
      ),
    );
    menu.value = options.includes(chosen) ? chosen : '';
  }
  menu.hidden = events.length === 0;
}

// ---------------------------------------------------------------------------------------
// Whether the robot will log the next match.

function renderReady() {
  const ready = state.ready;
  const section = $('ready-section');
  section.hidden = !ready;
  if (!ready) return;
  const checks = ready.checks.map((check) => {
    const off = Date.now() / 1000 - ready.time;
    if (check.name !== 'clock' || Math.abs(off) <= CLOCK_SECONDS) return check;
    const minutes = Math.round(Math.abs(off) / 60);
    const by =
      minutes < 120
        ? `${minutes} minutes`
        : minutes < 2880
          ? `${Math.round(minutes / 60)} hours`
          : `${Math.round(minutes / 1440)} days`;
    return {
      name: 'clock',
      state: 'warn',
      text: `The robot's clock is ${by} ${off > 0 ? 'behind' : 'ahead of'} this computer's`,
    };
  });
  const logs = robotLogs();
  // Said here even if it's been dismissed, for as long as it goes on.
  const last = logs.find((log) => !log.current);
  for (const issue of last ? quietIssues(last) : []) {
    if (issue.group === 'camera' || issue.tag.startsWith('SLOW')) {
      checks.push({
        name: 'camera',
        state: issue.level,
        text: `${sourceName(issue.source)} ${issue.level === 'bad' ? 'recorded nothing' : 'was slow'} in the last log`,
      });
    }
  }
  const worst = ['bad', 'warn'].find((level) =>
    checks.some((check) => check.state === level),
  );
  const logging = logs.some((log) => log.current);
  section.className = `ready ${worst || 'ok'}`;
  $('ready-heading').textContent = logging
    ? 'Logging now'
    : {bad: 'Not ready to log', warn: 'Check before the match'}[worst] ||
      'Ready to log';
  $('ready-checks').replaceChildren(
    ...checks.map((check) =>
      el(
        'span',
        {class: `check ${check.state}`},
        el(
          'span',
          {class: 'check-mark', 'aria-hidden': 'true'},
          {ok: '✓', warn: '!', bad: '✕'}[check.state],
        ),
        check.text,
      ),
    ),
  );
}

// ---------------------------------------------------------------------------------------
// What's wrong with the logs themselves.

/** "Camera 1" for "/camera1". */
function sourceName(source) {
  const camera = source.match(/^\/camera(\d+)$/);
  return camera ? `Camera ${camera[1]}` : source;
}

/** What `log` lacks, as issues: see `issuesOf`. */
function quietIssues(log) {
  return (log.quiet || []).map((quiet) => {
    const name = sourceName(quiet.source);
    const nothing = quiet.state === 'nothing';
    return {
      key: `${log.name} ${quiet.source} ${quiet.state}`,
      level: quiet.camera && nothing ? 'bad' : 'warn',
      group: quiet.camera && nothing ? 'camera' : 'other',
      tag: `${nothing ? 'NO' : 'SLOW'} ${name.toUpperCase()}`,
      title: logTitle(log),
      name: log.name,
      source: quiet.source,
      text: nothing
        ? quiet.camera
          ? `${name} recorded nothing. It has before.`
          : `Nothing from ${quiet.channels.join(', ')}. There has been before.`
        : `${name} recorded less than half as many images a second as it should.`,
    };
  });
}

/**
 * The same problem in log after log as one, from `issues` newest first, so one that goes on
 * and on doesn't fill the page.
 */
function mergeIssues(issues) {
  const merged = new Map();
  for (const issue of issues) {
    const id = issue.source ? issue.tag : issue.key;
    if (!merged.has(id)) merged.set(id, {...issue, all: []});
    merged.get(id).all.push(issue);
  }
  return [...merged.values()].map((issue) => {
    const {all} = issue;
    if (all.length === 1) return issue;
    const titles = [...new Set(all.map((each) => each.title))];
    const more = titles.length > 6 ? ` and ${titles.length - 6} more` : '';
    return {
      ...issue,
      title: `${all.length} logs`,
      name: `${titles.slice(0, 6).join(', ')}${more}`,
    };
  });
}

/** Tells the robot that what `issue` is about isn't used any more. */
async function stopUsing(issue) {
  const name = sourceName(issue.source);
  if (
    !confirm(
      `Stop expecting ${name}? Logs won't be marked as missing it unless it records again.`,
    )
  ) {
    return;
  }
  const first = issue.all[issue.all.length - 1];
  try {
    await api('/logs/unused', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({log: first.name, source: issue.source}),
    });
    showError('');
  } catch (error) {
    showError(`Couldn't stop expecting ${name}: ${error.message}`);
  }
  refresh();
}

function tagElement(issue) {
  return el(
    'span',
    {class: `tag ${issue.level}`, title: issue.text || ''},
    issue.tag,
  );
}

/** Problems someone has seen and dismissed in this browser. */
function dismissedKeys() {
  try {
    return new Set(JSON.parse(localStorage.getItem('logs.dismissed')) || []);
  } catch {
    return new Set();
  }
}

function setDismissed(keys) {
  try {
    localStorage.setItem('logs.dismissed', JSON.stringify([...keys]));
  } catch {
    showError("This browser won't remember what's dismissed");
  }
  render(true);
}

// ---------------------------------------------------------------------------------------
// What went wrong in a match.

function plural(count, kind) {
  const {one, many} = EVENT_KINDS[kind];
  return `${count} ${count === 1 ? one : many}`;
}

/** Tags for the worst things: critical errors and brownouts. */
function troubleTags(happened) {
  const counts = (happened && happened.counts) || {};
  return ['critical', 'brownout']
    .filter((kind) => counts[kind] > 0)
    .map((kind) =>
      el(
        'span',
        {
          class: `tag ${kind === 'critical' ? 'bad' : 'brownout'}`,
          title: happened.events
            .filter((event) => event.kind === kind)
            .slice(0, 5)
            .map((event) => event.text)
            .join('\n'),
        },
        `${EVENT_KINDS[kind].mark} ${plural(counts[kind], kind).toUpperCase()}`,
      ),
    );
}

/** What happened in each of `log`'s matches, or in all of a log that's of none. */
function happenedIn(log) {
  const summary = log.summary;
  if (!summary) return [];
  const all = (summary.matches || []).map((match) => match.happened);
  return (all.length > 0 ? all : [summary.run]).filter(Boolean);
}

/** Those tags for a whole log. */
function logTroubleTags(log) {
  const all = happenedIn(log);
  const counts = {};
  for (const {counts: some} of all) {
    for (const kind of Object.keys(some)) {
      counts[kind] = (counts[kind] || 0) + some[kind];
    }
  }
  return troubleTags({counts, events: all.flatMap((each) => each.events)});
}

/** "1:05" into the match, or "-0:10" before it. */
function clock(seconds) {
  const whole = Math.round(Math.abs(seconds));
  const sign = seconds < 0 && whole > 0 ? '-' : '';
  return `${sign}${Math.floor(whole / 60)}:${String(whole % 60).padStart(2, '0')}`;
}

function foxgloveAt(mcap, seconds) {
  const time = Math.max(0, seconds - LEAD_SECONDS) * 1000;
  return foxgloveLink(mcap, new Date(time).toISOString());
}

/** What a timeline covers: the match, not the wait for it. */
function matchSpan({periods, from, to}) {
  return periods.length > 0
    ? {zero: periods[0].start, last: periods[periods.length - 1].end}
    : {zero: from, last: to};
}

/**
 * When the robot was enabled in a match of `log`'s, and a mark for each thing that went wrong, which
 * opens Foxglove just before it.  `key` tells timelines apart; `mcap` is null if there's
 * nothing to open.  Clicking elsewhere on it comments on that moment.
 */
function timeline(log, happened, key, mcap) {
  const {periods, events} = happened;
  // What went wrong outside it is at the ends.
  const {zero, last} = matchSpan(happened);
  const span = Math.max(1, last - zero);
  const at = (time) => Math.min(1, Math.max(0, (time - zero) / span));
  const percent = (share) => `${(share * 100).toFixed(2)}%`;

  const bands = periods.map((period) => {
    const name = period.auto ? 'Auto' : 'Teleop';
    const width = at(period.end) - at(period.start);
    return el(
      'span',
      {
        class: `phase ${period.auto ? 'auto' : 'teleop'}`,
        style: `left:${percent(at(period.start))};width:${percent(width)}`,
        title: `${name}, ${clock(period.start - zero)} to ${clock(period.end - zero)}. Click to comment on this moment`,
      },
      el('span', {class: 'phase-name'}, width > 0.08 ? name : ''),
    );
  });

  const kinds = Object.keys(EVENT_KINDS);
  const clusters = [];
  for (const event of events) {
    const cluster = clusters[clusters.length - 1];
    if (cluster && at(event.time) - cluster.at < CLUSTER) {
      cluster.events.push(event);
    } else {
      clusters.push({at: at(event.time), events: [event]});
    }
  }
  const marks = clusters.map((cluster) => {
    const worst = kinds.find((kind) =>
      cluster.events.some((event) => event.kind === kind),
    );
    const first = cluster.events.find((event) => event.kind === worst);
    const lines = cluster.events
      .slice(0, 6)
      .map((event) => `${clock(event.time - zero)}  ${event.text}`);
    if (cluster.events.length > 6) {
      lines.push(`and ${cluster.events.length - 6} more`);
    }
    if (mcap) lines.push('Click to open Foxglove just before this');
    return el(
      mcap ? 'a' : 'span',
      {
        class: `mark ${worst}`,
        style: `left:${percent(cluster.at)}`,
        href: mcap ? foxgloveAt(mcap, first.time) : null,
        tabindex: mcap ? null : '0',
        role: mcap ? null : 'img',
        'aria-label': lines.join('. '),
        'data-tip': lines.join('\n'),
      },
      EVENT_KINDS[worst].mark,
      cluster.events.length > 1
        ? el('span', {class: 'mark-count'}, String(cluster.events.length))
        : null,
    );
  });

  // The same, to read.
  const total = kinds.reduce((sum, kind) => sum + happened.counts[kind], 0);
  const list =
    total === 0
      ? null
      : el(
          'details',
          {
            open: state.open.has(key),
            ontoggle: (event) => {
              if (event.target.open) state.open.add(key);
              else state.open.delete(key);
            },
          },
          el(
            'summary',
            {},
            kinds
              .filter((kind) => happened.counts[kind] > 0)
              .map((kind) => plural(happened.counts[kind], kind))
              .join(', '),
          ),
          el(
            'table',
            {class: 'events'},
            el(
              'tbody',
              {},
              events.map((event) =>
                el(
                  'tr',
                  {},
                  el(
                    'td',
                    {},
                    mcap
                      ? el(
                          'a',
                          {href: foxgloveAt(mcap, event.time)},
                          clock(event.time - zero),
                        )
                      : clock(event.time - zero),
                  ),
                  el(
                    'td',
                    {class: 'event-kind'},
                    el(
                      'span',
                      {class: `key ${event.kind}`, 'aria-hidden': 'true'},
                      EVENT_KINDS[event.kind].mark,
                    ),
                    EVENT_KINDS[event.kind].one,
                  ),
                  el('td', {}, event.text),
                  el(
                    'td',
                    {},
                    el(
                      'button',
                      {
                        type: 'button',
                        class: 'link',
                        disabled: log.current,
                        onclick: () => startComment(log, event.time),
                      },
                      'Comment',
                    ),
                  ),
                ),
              ),
            ),
          ),
          total > events.length
            ? el(
                'p',
                {class: 'muted'},
                `Only ${events.length} of ${total} are here. They're all in Foxglove.`,
              )
            : null,
        );
  const battery = batteryPreview(happened, true);
  if (periods.length === 0 && total === 0 && !battery) return null;
  return el(
    'div',
    {class: 'timeline'},
    battery,
    el(
      'div',
      {
        class: `track${log.current ? '' : ' commentable'}`,
        title: log.current ? null : 'Click to comment on this moment',
        onclick: (event) => {
          if (log.current || event.target.closest('.mark, .pin')) return;
          const box = event.currentTarget.getBoundingClientRect();
          const share = (event.clientX - box.left) / box.width;
          startComment(log, zero + Math.min(1, Math.max(0, share)) * span);
        },
      },
      bands,
      marks,
      commentPins(log, happened.from, happened.to, (time) => percent(at(time))),
    ),
    el(
      'div',
      {class: 'ends muted'},
      el('span', {}, clock(0)),
      el('span', {}, clock(last - zero)),
    ),
    list || el('span', {class: 'muted'}, 'Nothing went wrong'),
  );
}

// The voltages battery scales span, a flat battery to a fresh one, so that logs compare.
const BATTERY_MIN = 5;
const BATTERY_MAX = 13;

/** Where `volts` is on a battery scale, from 0 to 1. */
function batteryShare(volts) {
  const share = (volts - BATTERY_MIN) / (BATTERY_MAX - BATTERY_MIN);
  return Math.min(1, Math.max(0, share));
}

/**
 * A small graph of the battery's voltage in what `happened`, or null if it isn't known.  If it's
 * `aligned`, it's as wide as the timeline it's above.
 */
function batteryPreview(happened, aligned = false) {
  if (!happened || !happened.battery) return null;
  const {period, points} = happened.battery;
  if (points.length < 2) return null;
  const {zero, last} = matchSpan(happened);
  const span = Math.max(1, last - zero);
  const x = (time) => ((time - zero) / span) * 100;
  const y = (volts) => (1 - batteryShare(volts)) * 100;

  // A gap where nothing was logged, rather than a line across it.
  let path = '';
  points.forEach(([time, volts], index) => {
    const joined = index > 0 && time - points[index - 1][0] <= 3 * period;
    path += `${joined ? 'L' : 'M'}${x(time).toFixed(2)} ${y(volts).toFixed(2)}`;
  });
  const svgNode = (tag, attributes) => {
    const node = document.createElementNS('http://www.w3.org/2000/svg', tag);
    for (const [key, value] of Object.entries(attributes)) {
      node.setAttribute(key, value);
    }
    return node;
  };
  const line = svgNode('svg', {
    viewBox: '0 0 100 100',
    preserveAspectRatio: 'none',
    'aria-hidden': 'true',
  });
  line.append(svgNode('path', {d: path}));

  const lowest = points.reduce((low, point) => (point[1] < low[1] ? point : low));
  const say = ([time, volts]) => `${volts.toFixed(1)} V at ${clock(time - zero)}`;
  const summary = `Battery: lowest ${say(lowest)}, ${points[points.length - 1][1].toFixed(1)} V at the end`;
  const place = ([time, volts]) => `left:${x(time)}%;top:${y(volts)}%`;
  const cursor = el('span', {class: 'battery-cursor', hidden: true});
  const plot = el(
    'div',
    {
      class: 'battery-plot',
      tabindex: '0',
      role: 'img',
      'aria-label': summary,
      'data-tip': summary,
      onpointermove: (event) => {
        const box = plot.getBoundingClientRect();
        const time = zero + ((event.clientX - box.left) / box.width) * span;
        const nearest = points.reduce((near, point) =>
          Math.abs(point[0] - time) < Math.abs(near[0] - time) ? point : near,
        );
        cursor.hidden = false;
        cursor.style.cssText = place(nearest);
        cursor.dataset.tip = say(nearest);
        showTip(cursor);
      },
      onpointerleave: () => {
        cursor.hidden = true;
        showTip(null);
      },
    },
    line,
    el('span', {class: 'battery-low', style: place(lowest)}),
    cursor,
  );
  return el(
    'div',
    {class: `battery-preview${aligned ? ' aligned' : ''}`},
    el(
      'div',
      {class: 'battery-scale muted', 'aria-hidden': 'true'},
      el('span', {}, `${BATTERY_MAX} V`),
      el('span', {}, `${BATTERY_MIN} V`),
    ),
    plot,
  );
}

/** Shows the tooltip of `mark`, or none: see `setUpTips`. */
let showTip = () => {};

/** Shows what's under the mouse, or focused, in the tooltip. */
function setUpTips() {
  const tip = $('tip');
  let mark = null;
  showTip = (next) => {
    mark = next;
    place();
  };
  const place = () => {
    tip.hidden = !mark || !mark.isConnected;
    if (tip.hidden) mark = null;
    if (!mark) return;
    tip.textContent = mark.dataset.tip;
    const box = mark.getBoundingClientRect();
    const left = box.left + box.width / 2 - tip.offsetWidth / 2;
    const most = document.documentElement.clientWidth - tip.offsetWidth - 8;
    tip.style.left = `${Math.max(8, Math.min(most, left))}px`;
    const above = box.top - tip.offsetHeight - 6;
    tip.style.top = `${above < 8 ? box.bottom + 6 : above}px`;
  };
  const show = (event) => {
    mark = event.target.closest && event.target.closest('[data-tip]');
    place();
  };
  document.addEventListener('mouseover', show);
  document.addEventListener('focusin', show);
  // Focusing one can scroll to it.
  document.addEventListener('scroll', place, {passive: true});
}

// ---------------------------------------------------------------------------------------
// The matches side by side.

const COMPARE_COLUMNS = [
  {name: 'Match', value: (row) => row.order},
  {name: 'When', value: (row) => row.order},
  {name: 'Lowest battery', value: (row) => row.volts ?? Infinity},
  {name: 'Brownouts', kind: 'brownout'},
  {name: 'Critical errors', kind: 'critical'},
  {name: 'Errors', kind: 'error'},
  {name: 'Faults', kind: 'fault'},
];

function renderCompare() {
  const logs = state.logs.filter(wanted);
  const rows = [];
  // Oldest first, to see what's getting worse.
  for (const log of [...logs].reverse()) {
    const matches = (log.summary && log.summary.matches) || [];
    for (const match of matches) {
      if (!match.happened) continue;
      const battery = match.min_battery_voltage;
      rows.push({
        log,
        match,
        order: rows.length,
        volts: battery ? battery.volts : null,
        counts: match.happened.counts,
      });
    }
  }
  $('compare-section').hidden = rows.length < 2;
  if (rows.length < 2) return;
  const unread = logs.filter((log) => log.match && !log.summary).length;
  $('compare-unread').textContent =
    unread > 0
      ? `${unread} more ${unread === 1 ? 'log is' : 'logs are'} not converted yet, so not here.`
      : '';

  const {column, down} = state.sort;
  const valueOf = (row) => {
    const {kind, value} = COMPARE_COLUMNS[column];
    return kind ? row.counts[kind] : value(row);
  };
  rows.sort(
    (a, b) =>
      (valueOf(a) - valueOf(b) || a.order - b.order) * (down ? -1 : 1),
  );
  $('compare-head').replaceChildren(
    ...COMPARE_COLUMNS.map(({name}, index) =>
      el(
        'th',
        {
          'aria-sort':
            index === column ? (down ? 'descending' : 'ascending') : null,
        },
        el(
          'button',
          {
            type: 'button',
            class: 'sort',
            onclick: () => {
              // The most first, for a count.
              const first = Boolean(COMPARE_COLUMNS[index].kind);
              state.sort = {
                column: index,
                down: index === column ? !down : first,
              };
              render(true);
            },
          },
          name,
          index === column ? (down ? ' ↓' : ' ↑') : '',
        ),
      ),
    ),
  );

  const known = rows.map((row) => row.volts).filter((volts) => volts !== null);
  const lowest = Math.min(...known);
  const count = (row, kind) =>
    row.counts[kind] > 0
      ? el(
          'td',
          {},
          el(
            'span',
            {class: `key ${kind}`, 'aria-hidden': 'true'},
            EVENT_KINDS[kind].mark,
          ),
          el('strong', {}, String(row.counts[kind])),
        )
      : el('td', {class: 'muted'}, '0');
  const battery = (row) => {
    if (row.volts === null) return el('td', {class: 'muted'}, 'Not logged');
    const share = batteryShare(row.volts);
    const left = Math.min(1, Math.max(0, share)) * 100;
    return el(
      'td',
      {class: 'battery'},
      el('span', {class: 'volts'}, `${row.volts.toFixed(1)} V`),
      el(
        'span',
        {class: 'scale', 'aria-hidden': 'true'},
        el('span', {class: 'dot-value', style: `left:${left.toFixed(1)}%`}),
      ),
      row.volts === lowest && known.length > 1
        ? el('span', {class: 'muted'}, 'lowest')
        : null,
    );
  };
  $('compare-rows').replaceChildren(
    ...rows.map((row) => {
      const alone = {...row.log, summary: {matches: [row.match]}};
      return el(
        'tr',
        {},
        el(
          'td',
          {},
          el('strong', {}, matchShort(row.match)),
          ' ',
          allianceChips(alone),
          issuesOf(row.log.name).map(tagElement),
          tagChips(row.log),
        ),
        el('td', {class: 'muted'}, startText(row.log)),
        battery(row),
        count(row, 'brownout'),
        count(row, 'critical'),
        count(row, 'error'),
        count(row, 'fault'),
      );
    }),
  );
}
