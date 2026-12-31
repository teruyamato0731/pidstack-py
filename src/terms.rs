use crate::{Limits, limits};
use pidstack::{ControlTerms, Range};
use pyo3::exceptions::PyOverflowError;
use pyo3::prelude::*;

/// Immutable snapshot of one PID or Controller update.
///
/// Contributions are in output units. The integral is post-anti-windup,
/// unclamped_output is the total immediately before the final clamp, and
/// output is the adopted command. Effective bounds include output slew.
#[pyclass(name = "ControlTerms", module = "pidstack", frozen)]
#[derive(Clone, Copy)]
pub(super) struct PyControlTerms {
    /// Weighted proportional contribution.
    #[pyo3(get)]
    proportional: f64,
    /// Adopted integral contribution after anti-windup.
    #[pyo3(get)]
    integral: f64,
    /// Filtered, weighted derivative contribution.
    #[pyo3(get)]
    derivative: f64,
    /// Raw feedforward contribution, or None when disabled.
    #[pyo3(get)]
    feedforward: Option<f64>,
    /// Total command after anti-windup, before clipping.
    #[pyo3(get)]
    unclamped_output: f64,
    /// Adopted command after clipping.
    #[pyo3(get)]
    output: f64,
    /// Effective bounds (lower, upper); None represents an unbounded endpoint.
    #[pyo3(get)]
    effective_bounds: Limits,
}

impl PyControlTerms {
    pub(super) fn checked(terms: ControlTerms<f64>) -> PyResult<Self> {
        if ![
            terms.proportional,
            terms.integral,
            terms.derivative,
            terms.unclamped_output,
            terms.output,
        ]
        .into_iter()
        .chain(terms.feedforward)
        .all(f64::is_finite)
            || Range::new(
                terms.effective_bounds.lower(),
                terms.effective_bounds.upper(),
            )
            .is_err()
        {
            return Err(PyOverflowError::new_err(
                "control terms are not finite or bounds are invalid; intermediate calculations must be representable",
            ));
        }
        Ok(Self {
            proportional: terms.proportional,
            integral: terms.integral,
            derivative: terms.derivative,
            feedforward: terms.feedforward,
            unclamped_output: terms.unclamped_output,
            output: terms.output,
            effective_bounds: limits(terms.effective_bounds),
        })
    }
}

fn optional_repr(value: Option<f64>) -> String {
    value.map_or_else(|| "None".to_owned(), |v| format!("{v:?}"))
}

#[pymethods]
impl PyControlTerms {
    fn __repr__(&self) -> String {
        format!(
            "ControlTerms(proportional={:?}, integral={:?}, derivative={:?}, feedforward={}, unclamped_output={:?}, output={:?}, effective_bounds=({}, {}))",
            self.proportional,
            self.integral,
            self.derivative,
            optional_repr(self.feedforward),
            self.unclamped_output,
            self.output,
            optional_repr(self.effective_bounds.0),
            optional_repr(self.effective_bounds.1),
        )
    }
}
