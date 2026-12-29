use crate::{finite, invalid_config, positive_dt};
use pidstack::{
    ProfileReference, Reference, ReferenceGenerator, TrapezoidalProfiler, TrapezoidalProfilerConfig,
};
use pyo3::exceptions::{PyOverflowError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::PyFloat;

type Profile = TrapezoidalProfiler<f64>;
type Sample = ProfileReference<f64>;

fn config(max_velocity: f64, max_acceleration: f64) -> TrapezoidalProfilerConfig<f64> {
    TrapezoidalProfilerConfig {
        max_velocity,
        max_acceleration,
    }
}

fn velocity_within_limit(velocity: f64, max_velocity: f64) -> PyResult<()> {
    finite(velocity, "reference velocity")?;
    if velocity.abs() > max_velocity {
        return Err(PyValueError::new_err(
            "reference velocity exceeds the profile limit",
        ));
    }
    Ok(())
}

fn checked_sample(reference: Sample) -> PyResult<Sample> {
    if [
        reference.position,
        reference.velocity,
        reference.acceleration,
    ]
    .into_iter()
    .all(f64::is_finite)
    {
        Ok(reference)
    } else {
        Err(PyOverflowError::new_err("motion reference is not finite"))
    }
}

/// Immutable sampled motion reference with position, velocity and acceleration.
#[pyclass(name = "ProfileReference", module = "pidstack", frozen)]
#[derive(Clone, Copy)]
pub(super) struct PyProfileReference {
    #[pyo3(get)]
    position: f64,
    #[pyo3(get)]
    velocity: f64,
    #[pyo3(get)]
    acceleration: f64,
}

impl From<Sample> for PyProfileReference {
    fn from(value: Sample) -> Self {
        Self {
            position: value.position,
            velocity: value.velocity,
            acceleration: value.acceleration,
        }
    }
}

#[pymethods]
impl PyProfileReference {
    fn __repr__(&self) -> String {
        format!(
            "ProfileReference(position={:?}, velocity={:?}, acceleration={:?})",
            self.position, self.velocity, self.acceleration
        )
    }
}

/// Independent trapezoidal/triangular motion reference generator.
///
/// Limits are positive and finite, expressed in position units per second
/// and per second squared. Reset the initial state before tracking a goal.
#[pyclass(name = "TrapezoidalProfiler", module = "pidstack")]
pub(super) struct PyTrapezoidalProfiler {
    inner: Profile,
}

#[pymethods]
impl PyTrapezoidalProfiler {
    #[new]
    #[pyo3(signature = (*, max_velocity=1.0, max_acceleration=1.0))]
    fn new(max_velocity: f64, max_acceleration: f64) -> PyResult<Self> {
        let inner = Profile::new(config(max_velocity, max_acceleration)).map_err(invalid_config)?;
        Ok(Self { inner })
    }

    /// Configured velocity magnitude limit.
    #[getter]
    fn max_velocity(&self) -> f64 {
        self.inner.config().max_velocity
    }

    /// Configured acceleration magnitude limit.
    #[getter]
    fn max_acceleration(&self) -> f64 {
        self.inner.config().max_acceleration
    }

    /// Latest sampled reference; reading it does not advance the profile.
    #[getter]
    fn reference(&self) -> PyProfileReference {
        self.inner.reference().into()
    }

    /// Retune the velocity and acceleration limits without stepping.
    #[pyo3(signature = (*, max_velocity, max_acceleration))]
    fn configure(&mut self, max_velocity: f64, max_acceleration: f64) -> PyResult<()> {
        self.inner
            .configure(config(max_velocity, max_acceleration))
            .map_err(invalid_config)
    }

    /// Initialize the profile to a finite position and velocity within the limit.
    #[pyo3(signature = (position, velocity=0.0))]
    fn reset(&mut self, position: f64, velocity: f64) -> PyResult<()> {
        finite(position, "position")?;
        velocity_within_limit(velocity, self.inner.config().max_velocity)?;
        self.inner.reset(position, velocity);
        Ok(())
    }

    /// Advance once toward a finite goal over positive finite dt (seconds).
    /// Return the new immutable ProfileReference; invalid calls do not advance it.
    fn update(&mut self, goal: f64, dt: f64) -> PyResult<PyProfileReference> {
        finite(goal, "goal")?;
        positive_dt(dt)?;
        let mut next = self.inner;
        let sample = checked_sample(next.update(goal, dt))?;
        self.inner = next;
        Ok(sample.into())
    }
}

// Python selects the reference generator at runtime. One Rust Controller
// owns it; direct and profiled references preserve their distinct value types.
#[derive(Clone, Copy)]
pub(super) enum ReferenceValue {
    Direct(f64),
    Profiled(Sample),
}

impl Reference<f64> for ReferenceValue {
    fn position(self) -> f64 {
        match self {
            Self::Direct(target) => target,
            Self::Profiled(sample) => sample.position,
        }
    }
}

#[derive(Clone, Copy)]
pub(super) struct OptionalProfiler(Option<Profile>);

impl OptionalProfiler {
    pub(super) fn from_config(profiler: Option<&PyTrapezoidalProfiler>) -> PyResult<Self> {
        let inner = profiler
            .map(|p| Profile::new(p.inner.config()))
            .transpose()
            .map_err(invalid_config)?;
        Ok(Self(inner))
    }

    pub(super) fn reference(&self, py: Python<'_>, target: f64) -> PyResult<Py<PyAny>> {
        match self.0 {
            None => Ok(PyFloat::new(py, target).unbind().into_any()),
            Some(p) => Ok(Py::new(py, PyProfileReference::from(p.reference()))?.into_any()),
        }
    }

    pub(super) fn limits(&self) -> Option<(f64, f64)> {
        self.0
            .map(|p| (p.config().max_velocity, p.config().max_acceleration))
    }

    pub(super) fn configure(&mut self, max_velocity: f64, max_acceleration: f64) -> PyResult<()> {
        self.0
            .as_mut()
            .ok_or_else(|| PyValueError::new_err("controller has no profiler"))?
            .configure(config(max_velocity, max_acceleration))
            .map_err(invalid_config)
    }

    pub(super) fn validate_reset_velocity(&self, velocity: f64) -> PyResult<()> {
        if let Some(p) = self.0 {
            velocity_within_limit(velocity, p.config().max_velocity)
        } else {
            finite(velocity, "reference velocity")
        }
    }

    pub(super) fn validate_reference(&self) -> PyResult<()> {
        if let Some(p) = self.0 {
            checked_sample(p.reference())?;
        }
        Ok(())
    }
}

impl ReferenceGenerator<f64> for OptionalProfiler {
    type Reference = ReferenceValue;

    fn update(&mut self, goal: f64, dt: f64) -> Self::Reference {
        match &mut self.0 {
            None => ReferenceValue::Direct(goal),
            Some(p) => ReferenceValue::Profiled(p.update(goal, dt)),
        }
    }

    fn reset(&mut self, goal: f64, measurement: f64, reference_velocity: f64) -> Self::Reference {
        match &mut self.0 {
            None => ReferenceValue::Direct(goal),
            Some(p) => {
                p.reset(measurement, reference_velocity);
                ReferenceValue::Profiled(p.reference())
            }
        }
    }
}
