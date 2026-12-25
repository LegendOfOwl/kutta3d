//! Which result something was made from.

use std::sync::Arc;

/// Equal only for the very same result. It is kept and not just its address: a result that nobody holds is freed, and the
/// next one may get its place in memory and pass for the old one.
pub(crate) struct Origin<T>(Option<Arc<T>>);

impl<T> Origin<T> {
    pub(crate) fn of(result: Option<&Arc<T>>) -> Self {
        Origin(result.cloned())
    }
}

impl<T> Default for Origin<T> {
    fn default() -> Self {
        Origin(None)
    }
}

impl<T> PartialEq for Origin<T> {
    fn eq(&self, other: &Self) -> bool {
        match (&self.0, &other.0) {
            (Some(a), Some(b)) => Arc::ptr_eq(a, b),
            (None, None) => true,
            _ => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_new_result_never_passes_for_a_freed_one() {
        let first = Arc::new([1.0; 40]);
        let seen = Origin::of(Some(&first));
        assert!(seen == Origin::of(Some(&first.clone())) && seen != Origin::default());
        drop(first);
        // With the address alone one of these would be taken for the first.
        for _ in 0..100 {
            assert!(seen != Origin::of(Some(&Arc::new([1.0; 40]))));
        }
        assert!(Origin::<u8>::of(None) == Origin::default());
    }
}
