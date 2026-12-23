// Comments on a log, as in a shared document: threads beside the page, each on a moment of a
// match or on the whole log, with replies, and resolved once dealt with.  The robot and each
// laptop keep a copy and merge them (aos/network/robot_server/log_comments.rs), so a change
// is a new version of the comment.
'use strict';

/* global $, api, clock, el, foxgloveAt, logTitle, matchShort, matchSpan, plural, refresh, render,
   state */

const talk = {
  // The name of the log whose comments are beside the page, or null.
  log: null,
  // The moment a new comment is on, in the log's seconds, or null for all of it.
  at: null,
  // The comment being changed.
  editing: null,
  // What's been typed and not sent, by what it's for: `<log> new`, or `<log> <comment>`.
  drafts: new Map(),
  // The thread to scroll to.
  show: null,
  showResolved: false,
  error: '',
  drawn: '',
};

/** The threads on `log`, oldest first, each a first comment with its `replies`. */
function threadsOf(log) {
  const kept = (log.comments || []).filter(
    (comment) => !comment.deleted && !comment.tag,
  );
  return kept
    .filter((comment) => !comment.parent)
    .map((comment) => ({
      ...comment,
      replies: kept.filter((reply) => reply.parent === comment.id),
    }));
}

function openThreads(log) {
  return threadsOf(log).filter((thread) => !thread.resolved);
}

/** What was said in `log`'s comments, for the search box. */
function commentText(log) {
  return threadsOf(log)
    .flatMap((thread) => [thread, ...thread.replies])
    .flatMap((comment) => [comment.author, comment.text]);
}

function myName() {
  try {
    return localStorage.getItem('logs.author') || '';
  } catch {
    return '';
  }
}

/** What to call the moment `ms` of `log`: `0:45`, with the match if there are a few. */
function momentText(log, ms) {
  const seconds = ms / 1000;
  const matches = ((log.summary && log.summary.matches) || []).filter(
    (match) => match.happened,
  );
  const match = matches.find(
    ({happened}) => seconds >= happened.from && seconds <= happened.to,
  );
  const happened = match ? match.happened : log.summary && log.summary.run;
  if (!happened) return 'A moment in this log';
  const {zero} = matchSpan(happened);
  const time = `${seconds < zero ? '-' : ''}${clock(Math.abs(seconds - zero))}`;
  return match && matches.length > 1 ? `${matchShort(match)}, ${time}` : time;
}

function whenText(ms) {
  const date = new Date(ms);
  const today = date.toDateString() === new Date().toDateString();
  return date.toLocaleString(
    [],
    today
      ? {timeStyle: 'short'}
      : {month: 'short', day: 'numeric', hour: 'numeric', minute: '2-digit'},
  );
}

/** Shows `log`'s comments, to add one at `at` seconds, or on the whole log. */
function startComment(log, at = null) {
  openComments(log);
  talk.at = at === null ? null : Math.round(at * 1000);
  renderComments();
  const field = document.querySelector('#comments [data-draft$=" new"]');
  if (field) field.focus();
}

function openComments(log, thread = null) {
  if (talk.log !== log.name) {
    talk.at = null;
    talk.editing = null;
  }
  talk.log = log.name;
  talk.error = '';
  talk.show = thread;
  const found = threadsOf(log).find((each) => each.id === thread);
  if (found && found.resolved) talk.showResolved = true;
  renderComments();
}

function closeComments() {
  talk.log = null;
  renderComments();
}

/** Sends new versions of comments.  Whether it worked. */
async function sendComments(log, comments) {
  try {
    await api(`/logs/${encodeURIComponent(log.name)}/comments`, {
      method: 'PUT',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({comments}),
    });
    talk.error = '';
  } catch (error) {
    talk.error = `That wasn't saved: ${error.message}`;
  }
  await refresh();
  renderComments();
  return !talk.error;
}

/** `comment` as its next version, with `changes`. */
function changed(comment, changes) {
  const {replies, ...rest} = comment;
  return {...rest, ...changes, version: comment.version + 1};
}

/** Not crypto.randomUUID, which a page served over plain http doesn't have. */
function newId() {
  const random = crypto.getRandomValues(new Uint8Array(16));
  return [...random].map((byte) => byte.toString(16).padStart(2, '0')).join('');
}

/** Adds what's typed in the draft `key` as a comment, or a reply to `parent`. */
async function addComment(log, key, parent) {
  const text = (talk.drafts.get(key) || '').trim();
  if (!text) return;
  const author = myName().trim();
  if (!author) {
    talk.error = 'Say who you are first.';
    renderComments();
    $('comment-author').focus();
    return;
  }
  const comment = {
    id: newId(),
    parent,
    version: 1,
    author,
    text,
    created_ms: Date.now(),
    at_ms: parent ? null : talk.at,
  };
  if (await sendComments(log, [comment])) {
    talk.drafts.delete(key);
    if (!parent) {
      talk.at = null;
      talk.show = comment.id;
    }
    renderComments();
  }
}

/** A box to type in, whose text outlives being drawn again. */
function draftBox(key, placeholder, send, sendText, onCancel = null) {
  const button = el(
    'button',
    {
      type: 'button',
      class: 'primary',
      disabled: !(talk.drafts.get(key) || '').trim(),
      onclick: send,
    },
    sendText,
  );
  const field = el('textarea', {
    rows: '2',
    maxlength: '2000',
    placeholder,
    'aria-label': placeholder,
    'data-draft': key,
    oninput: () => {
      talk.drafts.set(key, field.value);
      button.disabled = !field.value.trim();
    },
    onkeydown: (event) => {
      if (event.key === 'Enter' && (event.ctrlKey || event.metaKey)) {
        event.preventDefault();
        send();
      }
    },
  });
  field.value = talk.drafts.get(key) || '';
  return el(
    'div',
    {class: 'draft'},
    field,
    el(
      'div',
      {class: 'draft-actions'},
      onCancel
        ? el('button', {type: 'button', onclick: onCancel}, 'Cancel')
        : null,
      button,
    ),
  );
}

function renderComment(log, comment) {
  const mine = comment.author === myName().trim();
  const key = `${log.name} ${comment.id} edit`;
  const stopEditing = () => {
    talk.editing = null;
    talk.drafts.delete(key);
    renderComments();
  };
  const replies = comment.replies || [];
  return el(
    'div',
    {class: 'comment'},
    el(
      'div',
      {class: 'comment-head'},
      el('b', {}, comment.author),
      el(
        'span',
        {class: 'muted'},
        `${whenText(comment.created_ms)}${comment.edited ? ', edited' : ''}`,
      ),
      mine && talk.editing !== comment.id
        ? el(
            'span',
            {class: 'comment-own'},
            el(
              'button',
              {
                type: 'button',
                class: 'link',
                onclick: () => {
                  talk.editing = comment.id;
                  talk.drafts.set(key, comment.text);
                  renderComments();
                },
              },
              'Edit',
            ),
            el(
              'button',
              {
                type: 'button',
                class: 'link',
                onclick: () => {
                  const what =
                    replies.length > 0
                      ? 'Delete this comment and its replies?'
                      : 'Delete this comment?';
                  if (!confirm(what)) return;
                  sendComments(log, [changed(comment, {deleted: true})]);
                },
              },
              'Delete',
            ),
          )
        : null,
    ),
    talk.editing === comment.id
      ? draftBox(
          key,
          'Change your comment',
          async () => {
            const text = (talk.drafts.get(key) || '').trim();
            if (!text) return;
            if (await sendComments(log, [changed(comment, {text, edited: true})]))
              stopEditing();
          },
          'Save',
          stopEditing,
        )
      : el('div', {class: 'comment-text'}, comment.text),
  );
}

function renderThread(log, thread) {
  const mcap = (log.mcaps || []).find((each) => each.name === `${log.name}.mcap`);
  const key = `${log.name} ${thread.id}`;
  return el(
    'div',
    {class: `thread${thread.resolved ? ' resolved' : ''}`, 'data-thread': thread.id},
    el(
      'div',
      {class: 'thread-head'},
      thread.at_ms === null
        ? el('span', {class: 'muted'}, 'Whole log')
        : mcap
          ? el(
              'a',
              {
                href: foxgloveAt(mcap.name, thread.at_ms / 1000),
                title: 'Open Foxglove just before this',
              },
              momentText(log, thread.at_ms),
            )
          : el('span', {class: 'muted'}, momentText(log, thread.at_ms)),
      el(
        'button',
        {
          type: 'button',
          onclick: () =>
            sendComments(log, [changed(thread, {resolved: !thread.resolved})]),
        },
        thread.resolved ? 'Reopen' : '✓ Resolve',
      ),
    ),
    renderComment(log, thread),
    thread.replies.map((reply) => renderComment(log, reply)),
    thread.resolved
      ? null
      : draftBox(key, 'Reply', () => addComment(log, key, thread.id), 'Reply'),
  );
}

/** Draws the comments beside the page, if there's something new to draw. */
function renderComments() {
  const panel = $('comments');
  const log = state.logs.find((each) => each.name === talk.log);
  panel.hidden = !log;
  document.body.classList.toggle('commenting', Boolean(log));
  const {at, editing, error, showResolved} = talk;
  const now = JSON.stringify([log || null, at, editing, error, showResolved]);
  if (log && (now !== talk.drawn || talk.show)) {
    const active = document.activeElement;
    const typing = active && active.dataset && active.dataset.draft;
    const selection = typing && [active.selectionStart, active.selectionEnd];

    $('comments-title').textContent = `Comments on ${logTitle(log)}`;
    $('comments-file').textContent = log.name;
    $('comments-error').textContent = error;
    const key = `${log.name} new`;
    $('comment-new').replaceChildren(
      el(
        'div',
        {class: 'thread-head'},
        el(
          'span',
          {class: 'muted'},
          at === null ? 'On the whole log' : `At ${momentText(log, at)}`,
        ),
        at === null
          ? null
          : el(
              'button',
              {
                type: 'button',
                class: 'link',
                onclick: () => {
                  talk.at = null;
                  renderComments();
                },
              },
              'Whole log instead',
            ),
      ),
      draftBox(
        key,
        'Add a comment',
        () => addComment(log, key, null),
        'Comment',
      ),
    );

    const threads = threadsOf(log);
    // In the order they happened, those on the whole log first.
    threads.sort((a, b) => (a.at_ms ?? -Infinity) - (b.at_ms ?? -Infinity) || 0);
    const open = threads.filter((thread) => !thread.resolved);
    const resolved = threads.filter((thread) => thread.resolved);
    $('comment-threads').replaceChildren(
      ...(open.length > 0
        ? open.map((thread) => renderThread(log, thread))
        : [el('p', {class: 'muted'}, 'No open comments.')]),
      ...(resolved.length > 0
        ? [
            el(
              'button',
              {
                type: 'button',
                class: 'link',
                'aria-expanded': String(showResolved),
                onclick: () => {
                  talk.showResolved = !talk.showResolved;
                  renderComments();
                },
              },
              `${showResolved ? 'Hide' : 'Show'} ${resolved.length} resolved`,
            ),
          ]
        : []),
      ...(showResolved ? resolved.map((thread) => renderThread(log, thread)) : []),
    );

    if (typing) {
      const again = [...panel.querySelectorAll('[data-draft]')].find(
        (field) => field.dataset.draft === typing,
      );
      if (again) {
        again.focus({preventScroll: true});
        again.setSelectionRange(...selection);
      }
    }
    if (talk.show) {
      const thread = [...panel.querySelectorAll('.thread')].find(
        (each) => each.dataset.thread === talk.show,
      );
      if (thread) {
        thread.scrollIntoView({block: 'nearest'});
        thread.classList.add('shown');
      }
      talk.show = null;
    }
  }
  talk.drawn = log ? now : '';
}

/** The button on a log's card. */
function commentsButton(log) {
  const count = openThreads(log).length;
  return el(
    'button',
    {
      type: 'button',
      disabled: log.current,
      onclick: () => (talk.log === log.name ? closeComments() : openComments(log)),
    },
    count > 0 ? `Comments (${count})` : 'Comment',
  );
}

/** Marks on a timeline from `from` to `to`, `at` giving each its place. */
function commentPins(log, from, to, place) {
  return openThreads(log)
    .filter(
      ({at_ms}) => at_ms !== null && at_ms >= from * 1000 && at_ms <= to * 1000,
    )
    .map((thread) => {
      const more = thread.replies.length;
      const said = `${thread.author}: ${thread.text}`;
      const tip = `${momentText(log, thread.at_ms)}  ${said.length > 200 ? `${said.slice(0, 200)}…` : said}${
        more > 0 ? `\n${more} ${more === 1 ? 'reply' : 'replies'}` : ''
      }`;
      return el(
        'button',
        {
          type: 'button',
          class: 'pin',
          style: `left:${place(thread.at_ms / 1000)}`,
          'aria-label': `Comment at ${tip}`,
          'data-tip': tip,
          onclick: () => openComments(log, thread.id),
        },
        String(1 + more),
      );
    });
}

/** What's being said about `log`, on its card: the last few open threads. */
function commentsPreview(log) {
  const threads = openThreads(log);
  if (threads.length === 0) return null;
  const shown = threads.slice(-2);
  return el(
    'div',
    {class: 'said'},
    shown.map((thread) =>
      el(
        'button',
        {
          type: 'button',
          class: 'said-line',
          onclick: () => openComments(log, thread.id),
        },
        el('b', {}, thread.author),
        ` ${thread.text}`,
      ),
    ),
  );
}

// ---------------------------------------------------------------------------------------
// Tags, which are kept with the comments so that every copy gets them.

/** What people tagged a log with, in any of these copies of it. */
function tagsOf(...copies) {
  const tags = copies
    .flatMap((log) => (log && log.comments) || [])
    .filter((comment) => comment.tag && !comment.deleted);
  return [...new Map(tags.map((tag) => [tag.id, tag.text])).values()];
}

function tagChips(...copies) {
  return tagsOf(...copies).map((tag) =>
    el('span', {class: 'badge note-tag'}, tag),
  );
}

/** The same for the same tag, however it's capitalized. */
function tagId(tag) {
  const letters = [...new TextEncoder().encode(tag.toLowerCase())];
  const hex = letters.map((byte) => byte.toString(16).padStart(2, '0')).join('');
  return `tag-${hex.slice(0, 60)}`;
}

function addTagButton(log) {
  if (log.current) return null;
  return el(
    'button',
    {type: 'button', class: 'badge add-tag', onclick: () => editTags(log)},
    tagsOf(log).length > 0 ? 'Edit tags' : '+ Tag',
  );
}

/** Changes `log`'s tags: those used on any log to choose from, and a box for a new one. */
function editTags(log) {
  const chosen = new Map(tagsOf(log).map((tag) => [tagId(tag), tag]));
  const used = new Map(
    state.logs.flatMap((each) => tagsOf(each)).map((tag) => [tagId(tag), tag]),
  );
  const field = $('tag-new');
  const draw = () => {
    $('tag-choices').replaceChildren(
      ...[...used]
        .sort(([, a], [, b]) => a.localeCompare(b))
        .map(([id, tag]) =>
          el(
            'button',
            {
              type: 'button',
              class: 'note-tag',
              'aria-pressed': String(chosen.has(id)),
              onclick: () => {
                if (!chosen.delete(id)) chosen.set(id, tag);
                draw();
              },
            },
            `${chosen.has(id) ? '✓ ' : ''}${tag}`,
          ),
        ),
    );
  };
  const addTyped = () => {
    const tag = field.value.trim().replace(/\s+/g, ' ');
    field.value = '';
    if (!tag) return false;
    const id = tagId(tag);
    if (!used.has(id)) used.set(id, tag);
    chosen.set(id, used.get(id));
    draw();
    return true;
  };
  field.value = '';
  $('tags-error').textContent = '';
  $('tags-title').textContent = `Tags on ${logTitle(log)}`;
  $('tag-add').onclick = () => {
    addTyped();
    field.focus();
  };
  // Enter adds what's typed; then, with nothing typed, saves.
  field.onkeydown = (event) => {
    if (event.key === 'Enter' && addTyped()) event.preventDefault();
  };
  $('tags-form').onsubmit = async (event) => {
    if (event.submitter && event.submitter.value === 'cancel') return;
    event.preventDefault();
    addTyped();
    const had = new Map(
      (log.comments || []).filter((each) => each.tag).map((each) => [each.id, each]),
    );
    const changes = [];
    for (const [id, tag] of had) {
      if (!tag.deleted && !chosen.has(id)) changes.push(changed(tag, {deleted: true}));
    }
    for (const [id, text] of chosen) {
      const old = had.get(id);
      if (old && !old.deleted) continue;
      changes.push({
        ...(old || {id, parent: null, version: 0}),
        version: old ? old.version + 1 : 1,
        author: myName().trim(),
        text,
        created_ms: Date.now(),
        at_ms: null,
        deleted: false,
        tag: true,
      });
    }
    if (changes.length > 0 && !(await sendComments(log, changes))) {
      $('tags-error').textContent = talk.error;
      return;
    }
    $('tags-dialog').close();
    render(true);
  };
  draw();
  $('tags-dialog').showModal();
}

function setUpComments() {
  $('comments-close').addEventListener('click', closeComments);
  const author = $('comment-author');
  author.value = myName();
  author.addEventListener('input', () => {
    try {
      localStorage.setItem('logs.author', author.value);
    } catch {
      talk.error = "This browser won't remember your name";
    }
    // Which comments can be changed goes by it.
    talk.drawn = '';
  });
  author.addEventListener('change', renderComments);
}
