use crate::{checked_output, finite, invalid_config, positive_dt};
use pidstack::{RateLimiter, RateLimiterConfig};
use pyo3::prelude::*;

/// Immutable rise and fall magnitudes in output units per second.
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

    #[staticmethod]
    fn symmetric(rate: f64) -> PyResult<Self> {
        Self::new(rate, rate)
    }

    #[getter]
    fn rise_rate(&self) -> f64 {
        self.inner.rise_rate
    }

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

    #[getter]
    fn config(&self) -> PyRateLimiterConfig {
        self.inner.config().into()
    }

    #[getter]
    fn value(&self) -> f64 {
        self.inner.value()
    }

    fn configure(&mut self, config: PyRef<'_, PyRateLimiterConfig>) -> PyResult<()> {
        self.inner.configure(config.inner).map_err(invalid_config)
    }

    fn reset(&mut self, value: f64) -> PyResult<()> {
        finite(value, "previous output")?;
        self.inner.reset(value);
        Ok(())
    }

    fn reachable(&self, dt: f64) -> PyResult<(f64, f64)> {
        positive_dt(dt)?;
        let range = self.inner.reachable(dt);
        Ok((
            checked_output(range.lower())?,
            checked_output(range.upper())?,
        ))
    }

    fn update(&mut self, target: f64, dt: f64) -> PyResult<f64> {
        finite(target, "target")?;
        self.reachable(dt)?;
        let mut next = self.inner;
        let output = checked_output(next.update(target, dt))?;
        self.inner = next;
        Ok(output)
    }
}
