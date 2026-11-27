//! Thins a node stream out to what the page can show.

use std::time::{Duration, Instant};

/// ~30 Hz to the page
pub const SHOW_PERIOD: Duration = Duration::from_millis(33);

/// Lets a message through every `period`, and always when its key changes,
/// so a state change or the final RW_STOP is never dropped.
pub struct Gate<K> {
    period: Duration,
    last: Option<(Instant, K)>,
}

impl<K: PartialEq> Gate<K> {
    pub fn new(period: Duration) -> Self {
        Gate { period, last: None }
    }

    pub fn pass(&mut self, now: Instant, key: K) -> bool {
        let open = match &self.last {
            None => true,
            Some((at, last)) => *last != key || now.duration_since(*at) >= self.period,
        };
        if open {
            self.last = Some((now, key));
        }
        open
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn thins_out_but_keeps_changes() {
        let t0 = Instant::now();
        let ms = |n| t0 + Duration::from_millis(n);
        let mut gate = Gate::new(Duration::from_millis(33));
        assert!(gate.pass(ms(0), 1)); // first
        assert!(!gate.pass(ms(5), 1)); // same key, too soon
        assert!(gate.pass(ms(10), 0)); // key changed (e.g. RW_STOP): always
        assert!(!gate.pass(ms(40), 0)); // 30 ms after the last one passed
        assert!(gate.pass(ms(43), 0)); // period over
    }
}
