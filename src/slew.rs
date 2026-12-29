use crate::{checked_output, finite, invalid_config, positive_dt};
use pidstack::{RateLimiter, RateLimiterConfig};
use pyo3::prelude::*;

/// Immutable rise and fall magnitudes in output units per second.
///
/// Rates must be nonnegative and finite. Zero prevents movement in that direction.
#[pyclass(name = "RateLimiterConfig", module = "pidstack", frozen)]
#[derive(Clone, Copy)]
pub(super) struct PyRateLimiterConfig {
    pub(super) inner: RateLimiterConfig<f64>,
}

impl From<RateLimiterConfig<f64>> for PyRateLimiterConfig {
    fn from(inner: RateLimiterConfig<f64>) -> Self {
        Self { inner }
    }
}

#[pymethods]
impl PyRateLimiterConfig {
    #[new]
    #[pyo3(signature = (*, rise_rate, fall_rate))]
    fn new(rise_rate: f64, fall_rate: f64) -> PyResult<Self> {
        let inner = RateLimiterConfig {
            rise_rate,
            fall_rate,
        };
        RateLimiter::new(inner).map_err(invalid_config)?;
        Ok(Self { inner })
    }

    /// Use the same rate magnitude for both directions.
    #[staticmethod]
    fn symmetric(rate: f64) -> PyResult<Self> {
        Self::new(rate, rate)
    }

    /// Maximum positive rate of change.
    #[getter]
    fn rise_rate(&self) -> f64 {
        self.inner.rise_rate
    }

    /// Maximum negative rate magnitude.
    #[getter]
    fn fall_rate(&self) -> f64 {
        self.inner.fall_rate
    }

    fn __repr__(&self) -> String {
        format!(
            "RateLimiterConfig(rise_rate={:?}, fall_rate={:?})",
            self.inner.rise_rate, self.inner.fall_rate
        )
    }
}

/// Independent rate limiter with an explicitly seeded last output.
#[pyclass(name = "RateLimiter", module = "pidstack")]
pub(super) struct PyRateLimiter {
    inner: RateLimiter<f64>,
}

#[pymethods]
impl PyRateLimiter {
    #[new]
    fn new(config: PyRef<'_, PyRateLimiterConfig>) -> PyResult<Self> {
        let inner = RateLimiter::new(config.inner).map_err(invalid_config)?;
        Ok(Self { inner })
    }

    /// Current immutable rate limits.
    #[getter]
    fn config(&self) -> PyRateLimiterConfig {
        self.inner.config().into()
    }

    /// Last adopted output.
    #[getter]
    fn value(&self) -> f64 {
        self.inner.value()
    }

    /// Change the limits without performing an update.
    fn configure(&mut self, config: PyRef<'_, PyRateLimiterConfig>) -> PyResult<()> {
        self.inner.configure(config.inner).map_err(invalid_config)
    }

    /// Seed the last output with a finite value.
    fn reset(&mut self, value: f64) -> PyResult<()> {
        finite(value, "previous output")?;
        self.inner.reset(value);
        Ok(())
    }

    /// Return the reachable (lower, upper) output interval over dt seconds.
    /// Does not modify the last output.
    fn reachable(&self, dt: f64) -> PyResult<(f64, f64)> {
        positive_dt(dt)?;
        let range = self.inner.reachable(dt);
        Ok((
            checked_output(range.lower())?,
            checked_output(range.upper())?,
        ))
    }

    /// Move toward target within the reachable interval and remember the output.
    /// dt must be positive and finite, in seconds.
    fn update(&mut self, target: f64, dt: f64) -> PyResult<f64> {
        finite(target, "target")?;
        self.reachable(dt)?;
        let mut next = self.inner;
        let output = checked_output(next.update(target, dt))?;
        self.inner = next;
        Ok(output)
    }
}
