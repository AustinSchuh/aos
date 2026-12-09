//! Matches each camera frame with its overlay, by capture time.
//!
//! The AprilTag detector sends a `TargetMap` for a frame some milliseconds after the frame itself.
//! It is stamped with the frame's capture time.  So each frame waits in a queue until the overlay
//! with exactly its capture time arrives.  If that doesn't happen before a deadline, the frame is
//! sent without one.
//!
//! Frames are always sent in capture order.  An overlay is never drawn on a different frame.  If
//! its frame was never queued, because the stream skipped it to limit the frame rate, the overlay
//! is dropped.
//!
//! If the detector hasn't sent anything for a while, frames don't wait at all, so a stopped
//! detector doesn't add latency.  They wait again after its next message.

use std::collections::VecDeque;

use crate::overlay::Overlay;

/// How long frames wait for their overlays.
#[derive(Clone, Copy, Debug)]
pub struct JoinOptions {
    /// The longest a frame waits for its overlay.
    pub max_wait_ns: i64,
    /// Frames don't wait if the detector has been silent for this long.
    pub absent_after_ns: i64,
}

/// A frame and what to draw on it, ready to encode.
#[derive(Debug)]
pub struct Ready<F> {
    pub frame: F,
    pub capture_ns: i64,
    /// `None` if the overlay didn't arrive in time, or if there is no detector.
    pub overlay: Option<Overlay>,
}

struct Waiting<F> {
    frame: F,
    capture_ns: i64,
    deadline_ns: i64,
}

/// One camera's frames waiting for their overlays.
pub struct Join<F> {
    options: JoinOptions,
    waiting: VecDeque<Waiting<F>>,
    /// When the last overlay arrived.
    last_overlay_ns: Option<i64>,
    /// The number of frames sent with their overlay.  `Streamer` logs this and the counts below,
    /// and then resets them.
    pub drawn: u64,
    /// The number of frames that waited, but were sent without their overlay.
    pub missed: u64,
    /// The number of overlays with no waiting frame.  Either the stream skipped the frame to limit
    /// its frame rate, or it was already sent at its deadline.
    pub unmatched: u64,
}

impl<F> Join<F> {
    pub fn new(options: JoinOptions) -> Self {
        Self {
            options,
            waiting: VecDeque::new(),
            last_overlay_ns: None,
            drawn: 0,
            missed: 0,
            unmatched: 0,
        }
    }

    /// Returns true if the detector has sent anything recently.
    fn detector_present(&self, now_ns: i64) -> bool {
        self.last_overlay_ns
            .is_some_and(|last| now_ns - last < self.options.absent_after_ns)
    }

    /// Adds a frame that was captured at `capture_ns` and arrived at `now_ns`.  Returns the frames
    /// that are ready to send, in order.
    pub fn add_frame(&mut self, frame: F, capture_ns: i64, now_ns: i64) -> Vec<Ready<F>> {
        if !self.detector_present(now_ns) {
            // There is no overlay to wait for.  Send the frames already waiting first, to stay in
            // order.
            let mut ready = self.flush_all();
            ready.push(Ready {
                frame,
                capture_ns,
                overlay: None,
            });
            return ready;
        }
        self.waiting.push_back(Waiting {
            frame,
            capture_ns,
            deadline_ns: now_ns + self.options.max_wait_ns,
        });
        Vec::new()
    }

    /// Adds an overlay that arrived at `now_ns`.  Returns the frames that are ready to send, in
    /// order.
    pub fn add_overlay(&mut self, overlay: Overlay, now_ns: i64) -> Vec<Ready<F>> {
        self.last_overlay_ns = Some(now_ns);
        let stamp = overlay.capture_ns;
        let mut ready = Vec::new();
        // The detector sends overlays in capture order, so the frames older than this one won't get
        // theirs.
        while self.waiting.front().is_some_and(|w| w.capture_ns < stamp) {
            self.missed += 1;
            ready.push(self.pop(None));
        }
        if self.waiting.front().is_some_and(|w| w.capture_ns == stamp) {
            self.drawn += 1;
            ready.push(self.pop(Some(overlay)));
        } else {
            self.unmatched += 1;
        }
        ready
    }

    /// Returns the frames whose deadline has passed at `now_ns`, without their overlays.
    pub fn expire(&mut self, now_ns: i64) -> Vec<Ready<F>> {
        let mut ready = Vec::new();
        while self
            .waiting
            .front()
            .is_some_and(|w| w.deadline_ns <= now_ns)
        {
            self.missed += 1;
            ready.push(self.pop(None));
        }
        ready
    }

    /// Returns the oldest waiting frame's deadline, or `None` if no frame is waiting.
    pub fn next_deadline_ns(&self) -> Option<i64> {
        self.waiting.front().map(|w| w.deadline_ns)
    }

    /// Removes the oldest waiting frame, and pairs it with `overlay`.  A frame must be waiting.
    fn pop(&mut self, overlay: Option<Overlay>) -> Ready<F> {
        let waiting = self.waiting.pop_front().expect("Checked before popping");
        Ready {
            frame: waiting.frame,
            capture_ns: waiting.capture_ns,
            overlay,
        }
    }

    /// Removes every waiting frame, without their overlays.
    fn flush_all(&mut self) -> Vec<Ready<F>> {
        let mut ready = Vec::new();
        while !self.waiting.is_empty() {
            self.missed += 1;
            ready.push(self.pop(None));
        }
        ready
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: i64 = 1_000_000;
    const OPTIONS: JoinOptions = JoinOptions {
        max_wait_ns: 50 * MS,
        absent_after_ns: 1000 * MS,
    };

    fn stamped(capture_ns: i64) -> Overlay {
        Overlay {
            capture_ns,
            lines: vec![],
        }
    }

    fn captures(ready: &[Ready<&str>]) -> Vec<(i64, bool)> {
        ready
            .iter()
            .map(|r| (r.capture_ns, r.overlay.is_some()))
            .collect()
    }

    /// Returns a `Join` whose detector has sent something, so frames wait for it.
    fn with_detector() -> Join<&'static str> {
        let mut join = Join::new(OPTIONS);
        assert!(join.add_overlay(stamped(0), 0).is_empty());
        join
    }

    #[test]
    fn without_a_detector_frames_go_straight_out() {
        let mut join = Join::new(OPTIONS);
        let ready = join.add_frame("a", 100 * MS, 101 * MS);
        assert_eq!(captures(&ready), vec![(100 * MS, false)]);
        assert_eq!(join.next_deadline_ns(), None);
    }

    #[test]
    fn each_frame_gets_exactly_its_own_overlay() {
        let mut join = with_detector();
        assert!(join.add_frame("a", 100 * MS, 101 * MS).is_empty());
        assert!(join.add_frame("b", 116 * MS, 117 * MS).is_empty());
        assert_eq!(join.next_deadline_ns(), Some(151 * MS));
        // The detector answers for a, then b.
        let ready = join.add_overlay(stamped(100 * MS), 105 * MS);
        assert_eq!(captures(&ready), vec![(100 * MS, true)]);
        assert_eq!(ready[0].frame, "a");
        let ready = join.add_overlay(stamped(116 * MS), 121 * MS);
        assert_eq!(captures(&ready), vec![(116 * MS, true)]);
        assert_eq!(join.drawn, 2);
        assert_eq!(join.next_deadline_ns(), None);
    }

    #[test]
    fn a_frame_whose_overlay_never_comes_goes_out_at_its_deadline() {
        let mut join = with_detector();
        join.add_frame("a", 100 * MS, 101 * MS);
        assert!(join.expire(150 * MS).is_empty());
        let ready = join.expire(151 * MS);
        assert_eq!(captures(&ready), vec![(100 * MS, false)]);
        assert_eq!(join.missed, 1);
        // The overlay arrives after all.  It is too late, and must not be drawn on another frame.
        let unmatched = join.unmatched;
        assert!(join.add_overlay(stamped(100 * MS), 160 * MS).is_empty());
        assert_eq!(join.unmatched, unmatched + 1);
    }

    #[test]
    fn later_overlays_release_earlier_frames_that_missed_theirs() {
        let mut join = with_detector();
        join.add_frame("a", 100 * MS, 101 * MS);
        join.add_frame("b", 116 * MS, 117 * MS);
        // The detector skipped frame a.
        let ready = join.add_overlay(stamped(116 * MS), 120 * MS);
        assert_eq!(captures(&ready), vec![(100 * MS, false), (116 * MS, true)]);
    }

    #[test]
    fn overlays_for_skipped_frames_are_ignored() {
        let mut join = with_detector();
        // The stream took frames at 100 and 133 ms, skipping 116 to keep to 30 fps.
        join.add_frame("a", 100 * MS, 101 * MS);
        assert_eq!(
            captures(&join.add_overlay(stamped(100 * MS), 104 * MS)),
            vec![(100 * MS, true)]
        );
        assert!(join.add_overlay(stamped(116 * MS), 120 * MS).is_empty());
        join.add_frame("c", 133 * MS, 134 * MS);
        assert_eq!(
            captures(&join.add_overlay(stamped(133 * MS), 137 * MS)),
            vec![(133 * MS, true)]
        );
    }

    #[test]
    fn a_silent_detector_stops_holding_up_the_video() {
        let mut join = with_detector();
        join.add_frame("a", 100 * MS, 101 * MS);
        // The detector has been silent for a second.  The waiting frame and the new one are both
        // sent now.
        let ready = join.add_frame("b", 1100 * MS, 1101 * MS);
        assert_eq!(
            captures(&ready),
            vec![(100 * MS, false), (1100 * MS, false)]
        );
        // The detector sends something again, so frames wait again.
        join.add_overlay(stamped(1150 * MS), 1155 * MS);
        assert!(join.add_frame("c", 1200 * MS, 1201 * MS).is_empty());
    }
}
