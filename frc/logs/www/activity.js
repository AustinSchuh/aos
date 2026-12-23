// What's being downloaded and converted, in the corner of the page however far down it is, and
// what's just become ready to open in Foxglove.
'use strict';

/* global $, api, bytes, cancelJob, el, foxgloveLink, logTitle, matchesOf, matchTime, refresh,
   robotLogs, state */

const PROGRESS_MS = 500;
// How far back a download's speed is measured.
const SPEED_MS = 8000;

const activity = {
  // What each job was last seen doing, or null before the first look.
  seen: null,
  // The jobs that finished and haven't been opened or closed.
  ready: [],
  // What this page asked for: jobs' IDs, and files being saved.  A robot does others' too.
  asked: new Set(),
  // Each download's `[when, bytes]` lately.
  speeds: new Map(),
  drawn: '',
};

const isActive = (job) => job.state === 'running' || job.state === 'queued';

function logNamed(name) {
  return [...state.logs, ...robotLogs()].find((log) => log.name === name);
}

function jobTitle(job) {
  const log = logNamed(job.log);
  return log && matchesOf(log).length > 0 ? logTitle(log) : job.log;
}

function timeLeft(seconds) {
  if (seconds < 60) return `${Math.max(1, Math.round(seconds))} s left`;
  return `${Math.round(seconds / 60)} min left`;
}

/** How far `job` is, in words. */
function jobText(job) {
  const what = {pull: 'Downloading', save: 'Saving', convert: 'Converting'}[job.kind];
  if (job.state === 'queued') return `${what}: waiting`;
  if (job.kind === 'convert') {
    if (job.phase === 'analyzing') return 'Finding matches and errors';
    return job.done_bytes > 0
      ? `Converting for Foxglove, ${bytes(job.done_bytes)} so far`
      : 'Converting for Foxglove';
  }
  if (!job.total_bytes) return what;
  const parts = [
    `${what} ${Math.floor((100 * job.done_bytes) / job.total_bytes)}%`,
    `${bytes(job.done_bytes)} of ${bytes(job.total_bytes)}`,
  ];
  const speeds = activity.speeds.get(job.id) || [];
  if (speeds.length > 1) {
    const [[from, had], [to, has]] = [speeds[0], speeds[speeds.length - 1]];
    const speed = ((has - had) * 1000) / (to - from);
    if (speed > 0 && to - from >= 1000) {
      parts.push(`${bytes(speed)}/s`);
      parts.push(timeLeft((job.total_bytes - job.done_bytes) / speed));
    }
  }
  return parts.join(', ');
}

/** A job's progress, which `updateJobLines` keeps up to date without drawing it again. */
function jobLine(job) {
  const line = el(
    'div',
    {class: 'job', 'data-job': job.id},
    el('span', {class: 'job-text'}),
    el('progress', {'aria-label': `Progress of ${jobTitle(job)}`}),
    el('button', {type: 'button', onclick: () => cancelJob(job.id)}, 'Cancel'),
  );
  updateJobLine(line, job);
  return line;
}

function updateJobLine(line, job) {
  line.querySelector('.job-text').textContent = jobText(job);
  const bar = line.querySelector('progress');
  // Without a value, it only says that something's happening.
  if (job.state === 'running' && job.kind !== 'convert' && job.total_bytes > 0) {
    bar.max = job.total_bytes;
    bar.value = job.done_bytes;
  } else {
    bar.removeAttribute('value');
  }
  bar.hidden = job.state === 'queued';
}

/** Something that's done: what it is, and the way into Foxglove. */
function readyCard(job) {
  const log = logNamed(job.log);
  const close = () => {
    activity.ready = activity.ready.filter((other) => other !== job);
    updateActivity();
  };
  const mcap = job.kind === 'convert' ? job.mcap : /\.mcap$/.test(job.file) && job.file;
  const first = log && log.summary && (log.summary.matches || [])[0];
  return el(
    'div',
    {class: 'ready-card'},
    el(
      'div',
      {class: 'section-head'},
      el(
        'strong',
        {},
        job.kind === 'convert' ? `${jobTitle(job)} is ready` : `Saved ${job.file}`,
      ),
      el('button', {type: 'button', 'aria-label': 'Close', onclick: close}, '✕'),
    ),
    mcap
      ? el(
          'a',
          {
            class: 'button primary',
            href: foxgloveLink(mcap, first && matchTime(first)),
            onclick: () => setTimeout(close),
          },
          'Open in Foxglove',
        )
      : null,
  );
}

/** Notices what's started and finished, and shows how far everything is. */
function updateActivity() {
  const now = Date.now();
  const seen = new Map();
  for (const job of state.jobs) {
    // A server that's restarted uses its IDs again.
    const key = `${job.id} ${job.kind} ${job.log}`;
    seen.set(key, job.state);
    if (isActive(job)) {
      const speeds = activity.speeds.get(job.id) || [];
      speeds.push([now, job.done_bytes]);
      while (now - speeds[0][0] > SPEED_MS) speeds.shift();
      activity.speeds.set(job.id, speeds);
      continue;
    }
    activity.speeds.delete(job.id);
    const wasSeen = activity.seen === null || activity.seen.get(key) === 'done';
    if (job.state !== 'done' || wasSeen) continue;
    // Once a log's downloaded, it's converted: that's when it's ready.
    const asked =
      job.kind === 'convert'
        ? state.mode === 'laptop' || activity.asked.has(job.id)
        : job.kind === 'save' && activity.asked.has(job.file);
    if (asked) activity.ready.push(job);
  }
  activity.seen = seen;

  const active = state.jobs.filter(isActive);
  const drawn = JSON.stringify([
    active.map((job) => [job.id, jobTitle(job)]),
    activity.ready.map((job) => [job.id, jobTitle(job)]),
  ]);
  if (drawn !== activity.drawn) {
    activity.drawn = drawn;
    $('activity').hidden = active.length + activity.ready.length === 0;
    $('ready-cards').replaceChildren(...activity.ready.map(readyCard));
    $('active-jobs').replaceChildren(
      ...active.map((job) =>
        el('div', {class: 'active-job'}, el('strong', {}, jobTitle(job)), jobLine(job)),
      ),
    );
  }
  for (const line of document.querySelectorAll('[data-job]')) {
    const job = state.jobs.find((each) => String(each.id) === line.dataset.job);
    if (job) updateJobLine(line, job);
  }
}

/** Follows progress more often than the rest of the page, while there is any. */
async function followProgress() {
  const before = state.jobs.filter(isActive).map((job) => `${job.id} ${job.state}`);
  if (before.length > 0) {
    try {
      state.jobs = (await api('/logs/jobs')).jobs || [];
      updateActivity();
      const after = state.jobs.filter(isActive).map((job) => `${job.id} ${job.state}`);
      if (after.join() !== before.join()) await refresh();
    } catch {
      // `refresh` says when the server's gone.
    }
  }
  setTimeout(followProgress, PROGRESS_MS);
}

/** What a link that saves `file` needs so that its progress shows. */
function onSave(file) {
  return () => {
    activity.asked.add(file);
    // Once the server has started sending it.
    setTimeout(refresh, 300);
  };
}
