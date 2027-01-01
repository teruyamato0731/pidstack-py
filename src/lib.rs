use pidstack::{
    AntiWindup, ConfigError, Controller, ControllerConfig, NoFeedforward, Pid, PidConfig, Range,
    RateLimiter,
};
use pyo3::PyTraverseError;
use pyo3::exceptions::{PyOverflowError, PyValueError};
use pyo3::gc::PyVisit;
use pyo3::prelude::*;

mod feedforward;
use feedforward::PythonFeedforward;
mod profile;
use profile::{OptionalProfiler, PyProfileReference, PyTrapezoidalProfiler};
mod slew;
use slew::{PyRateLimiter, PyRateLimiterConfig};
mod terms;
use terms::PyControlTerms;

fn invalid_config(error: ConfigError) -> PyErr {
    PyValueError::new_err(format!("invalid pidstack configuration: {error:?}"))
}

fn finite(value: f64, name: &str) -> PyResult<()> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(PyValueError::new_err(format!("{name} must be finite")))
    }
}

fn positive_dt(dt: f64) -> PyResult<()> {
    if dt.is_finite() && dt > 0.0 {
        Ok(())
    } else {
        Err(PyValueError::new_err("dt must be positive and finite"))
    }
}

/// Anti-windup mode selected at controller construction.
///
/// NONE leaves the integrator unrestricted. PARTIAL_INTEGRATION limits the
/// integral increment when the total output would saturate.
#[pyclass(
    name = "AntiWindup",
    module = "pidstack",
    rename_all = "SCREAMING_SNAKE_CASE",
    frozen,
    eq,
    hash,
    from_py_object
)]
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
enum PyAntiWindup {
    None,
    PartialIntegration,
}

impl From<PyAntiWindup> for AntiWindup {
    fn from(value: PyAntiWindup) -> Self {
        match value {
            PyAntiWindup::None => Self::None,
            PyAntiWindup::PartialIntegration => Self::PartialIntegration,
        }
    }
}

impl From<AntiWindup> for PyAntiWindup {
    fn from(value: AntiWindup) -> Self {
        match value {
            AntiWindup::None => Self::None,
            AntiWindup::PartialIntegration => Self::PartialIntegration,
        }
    }
}

type Limits = (Option<f64>, Option<f64>);

fn bounds(limits: Limits) -> PyResult<Range<f64>> {
    Range::new(
        limits.0.unwrap_or(f64::NEG_INFINITY),
        limits.1.unwrap_or(f64::INFINITY),
    )
    .map_err(invalid_config)
}

fn limits(bounds: Range<f64>) -> Limits {
    (
        bounds.lower().is_finite().then_some(bounds.lower()),
        bounds.upper().is_finite().then_some(bounds.upper()),
    )
}

fn checked_output(value: f64) -> PyResult<f64> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(PyOverflowError::new_err(
            "PID command is not finite; intermediate calculations must be representable",
        ))
    }
}

/// Immutable numeric configuration for a two-degree-of-freedom PID.
///
/// kp, ki and kd are the proportional, integral and derivative gains.
/// beta and gamma are the proportional and derivative setpoint weights;
/// tau_d is the derivative filter time constant in seconds (zero disables it).
#[pyclass(name = "PidConfig", module = "pidstack", frozen)]
#[derive(Clone, Copy)]
struct PyPidConfig {
    inner: PidConfig<f64>,
}

#[pymethods]
impl PyPidConfig {
    #[new]
    #[pyo3(signature = (*, kp=0.0, ki=0.0, kd=0.0, beta=1.0, gamma=1.0, tau_d=0.0))]
    fn new(kp: f64, ki: f64, kd: f64, beta: f64, gamma: f64, tau_d: f64) -> PyResult<Self> {
        let inner = PidConfig {
            kp,
            ki,
            kd,
            beta,
            gamma,
            tau_d,
        };
        inner.validate().map_err(invalid_config)?;
        Ok(Self { inner })
    }

    /// Proportional gain.
    #[getter]
    fn kp(&self) -> f64 {
        self.inner.kp
    }

    /// Integral gain.
    #[getter]
    fn ki(&self) -> f64 {
        self.inner.ki
    }

    /// Derivative gain.
    #[getter]
    fn kd(&self) -> f64 {
        self.inner.kd
    }

    /// Proportional setpoint weight.
    #[getter]
    fn beta(&self) -> f64 {
        self.inner.beta
    }

    /// Derivative setpoint weight.
    #[getter]
    fn gamma(&self) -> f64 {
        self.inner.gamma
    }

    /// Derivative filter time constant in seconds.
    #[getter]
    fn tau_d(&self) -> f64 {
        self.inner.tau_d
    }

    fn __repr__(&self) -> String {
        let c = self.inner;
        format!(
            "PidConfig(kp={:?}, ki={:?}, kd={:?}, beta={:?}, gamma={:?}, tau_d={:?})",
            c.kp, c.ki, c.kd, c.beta, c.gamma, c.tau_d
        )
    }
}

fn config_or_default(config: Option<PyRef<'_, PyPidConfig>>) -> PidConfig<f64> {
    config.map_or_else(PidConfig::default, |c| c.inner)
}

/// Feedback with a reference supplied at each update.
///
/// Pass a PidConfig and an optional AntiWindup mode. Each update returns the
/// bounded feedback command; dt is a positive finite period in seconds.
#[pyclass(name = "Pid", module = "pidstack")]
struct PyPid {
    inner: Pid<f64>,
}

#[pymethods]
impl PyPid {
    #[new]
    #[pyo3(signature = (config=None, *, anti_windup=PyAntiWindup::None))]
    fn new(config: Option<PyRef<'_, PyPidConfig>>, anti_windup: PyAntiWindup) -> PyResult<Self> {
        let inner = Pid::with_anti_windup(config_or_default(config), anti_windup.into())
            .map_err(invalid_config)?;
        Ok(Self { inner })
    }

    /// Current immutable PID configuration.
    #[getter]
    fn config(&self) -> PyPidConfig {
        PyPidConfig {
            inner: self.inner.config(),
        }
    }

    /// Anti-windup mode selected when this PID was created.
    #[getter]
    fn anti_windup(&self) -> PyAntiWindup {
        self.inner.anti_windup().into()
    }

    /// Retune gains and weights without performing a control update.
    fn configure(&mut self, config: PyRef<'_, PyPidConfig>) -> PyResult<()> {
        self.inner.configure(config.inner).map_err(invalid_config)
    }

    /// Initialize feedback history using the current reference and measurement.
    fn reset(&mut self, target: f64, measurement: f64) -> PyResult<()> {
        finite(target, "target")?;
        finite(measurement, "measurement")?;
        self.inner.reset(target, measurement);
        Ok(())
    }

    /// Advance feedback once and return the bounded command.
    ///
    /// output_limits is (lower, upper); None means unbounded on that side.
    /// Invalid samples or nonpositive/nonfinite dt raise ValueError.
    #[pyo3(signature = (target, measurement, dt, *, output_limits=(None, None)))]
    fn update(
        &mut self,
        target: f64,
        measurement: f64,
        dt: f64,
        output_limits: Limits,
    ) -> PyResult<f64> {
        finite(target, "target")?;
        finite(measurement, "measurement")?;
        positive_dt(dt)?;
        let bounds = bounds(output_limits)?;
        let mut next = self.inner;
        let output = checked_output(next.update_bounded(target, measurement, dt, bounds))?;
        self.inner = next;
        Ok(output)
    }

    /// Advance feedback once, returning the actual terms and bounded command.
    /// Like update, output_limits is (lower, upper), with None for unbounded.
    /// Nonfinite returned contributions or command raise OverflowError without
    /// committing the native state.
    #[pyo3(signature = (target, measurement, dt, *, output_limits=(None, None)))]
    fn update_with_terms(
        &mut self,
        target: f64,
        measurement: f64,
        dt: f64,
        output_limits: Limits,
    ) -> PyResult<PyControlTerms> {
        finite(target, "target")?;
        finite(measurement, "measurement")?;
        positive_dt(dt)?;
        let bounds = bounds(output_limits)?;
        let mut next = self.inner;
        let terms = PyControlTerms::checked(next.update_bounded_with_terms(
            target,
            measurement,
            dt,
            bounds,
        ))?;
        self.inner = next;
        Ok(terms)
    }
}

// The Rust core statically distinguishes enabled/disabled FF and slew.
// OptionalProfiler keeps the reference axis shared; no control math is duplicated.
#[derive(Clone)]
enum ControllerState {
    NoSlew(Controller<f64, OptionalProfiler>),
    Slew(Controller<f64, OptionalProfiler, NoFeedforward, RateLimiter<f64>>),
    Feedforward(Controller<f64, OptionalProfiler, PythonFeedforward>),
    FeedforwardSlew(Controller<f64, OptionalProfiler, PythonFeedforward, RateLimiter<f64>>),
}

impl ControllerState {
    fn python_feedforward(&self) -> Option<&PythonFeedforward> {
        match self {
            Self::Feedforward(controller) => Some(controller.feedforward()),
            Self::FeedforwardSlew(controller) => Some(controller.feedforward()),
            _ => None,
        }
    }

    fn python_feedforward_mut(&mut self) -> Option<&mut PythonFeedforward> {
        match self {
            Self::Feedforward(controller) => Some(controller.feedforward_mut()),
            Self::FeedforwardSlew(controller) => Some(controller.feedforward_mut()),
            _ => None,
        }
    }
}

macro_rules! controller_call {
    ($state:expr, $method:ident $(, $args:expr)* $(,)?) => {
        match $state {
            ControllerState::NoSlew(controller) => controller.$method($($args),*),
            ControllerState::Slew(controller) => controller.$method($($args),*),
            ControllerState::Feedforward(controller) => controller.$method($($args),*),
            ControllerState::FeedforwardSlew(controller) => controller.$method($($args),*),
        }
    };
}

/// Controller with a held target, optional motion profile, feedforward and command slew.
///
/// Supply a PidConfig; optional components are keyword arguments. A profiler
/// is copied by configuration and its state is owned by this Controller.
/// feedforward, if supplied, receives (target, dt) in direct mode or
/// (ProfileReference, dt) in profiled mode. Output limits and slew act on
/// the total feedback plus feedforward command.
///
/// Set target, then call update(measurement, dt) once per control cycle.
#[pyclass(name = "Controller", module = "pidstack")]
struct PyController {
    inner: ControllerState,
}

#[pymethods]
impl PyController {
    #[new]
    #[pyo3(signature = (config=None, *, output_limits=(None, None), anti_windup=PyAntiWindup::None, profiler=None, output_slew=None, feedforward=None))]
    fn new(
        py: Python<'_>,
        config: Option<PyRef<'_, PyPidConfig>>,
        output_limits: Limits,
        anti_windup: PyAntiWindup,
        profiler: Option<PyRef<'_, PyTrapezoidalProfiler>>,
        output_slew: Option<PyRef<'_, PyRateLimiterConfig>>,
        feedforward: Option<Py<PyAny>>,
    ) -> PyResult<Self> {
        let builder = Controller::builder(ControllerConfig {
            pid: config_or_default(config),
            output_bounds: bounds(output_limits)?,
        })
        .anti_windup(anti_windup.into())
        .profiler(OptionalProfiler::from_config(profiler.as_deref())?);
        let inner = match (feedforward, output_slew) {
            (None, None) => ControllerState::NoSlew(builder.build().map_err(invalid_config)?),
            (None, Some(config)) => ControllerState::Slew(
                builder
                    .output_slew(config.inner)
                    .map_err(invalid_config)?
                    .build()
                    .map_err(invalid_config)?,
            ),
            (Some(callback), None) => ControllerState::Feedforward(
                builder
                    .feedforward(PythonFeedforward::new(py, callback)?)
                    .build()
                    .map_err(invalid_config)?,
            ),
            (Some(callback), Some(config)) => ControllerState::FeedforwardSlew(
                builder
                    .feedforward(PythonFeedforward::new(py, callback)?)
                    .output_slew(config.inner)
                    .map_err(invalid_config)?
                    .build()
                    .map_err(invalid_config)?,
            ),
        };
        Ok(Self { inner })
    }

    /// Current immutable PID configuration.
    #[getter]
    fn config(&self) -> PyPidConfig {
        PyPidConfig {
            inner: controller_call!(&self.inner, config).pid,
        }
    }

    /// Amplitude bounds (lower, upper); None means unbounded.
    #[getter]
    fn output_limits(&self) -> Limits {
        limits(controller_call!(&self.inner, config).output_bounds)
    }

    /// Anti-windup mode selected when this Controller was created.
    #[getter]
    fn anti_windup(&self) -> PyAntiWindup {
        controller_call!(&self.inner, anti_windup).into()
    }

    /// Held goal; assigning a new goal does not itself advance the controller.
    #[getter]
    fn target(&self) -> f64 {
        controller_call!(&self.inner, target)
    }

    /// Latest applied profile sample, or the scalar target in direct mode.
    #[getter]
    fn reference(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        controller_call!(&self.inner, profiler).reference(py, controller_call!(&self.inner, target))
    }

    /// Maximum velocity and acceleration, or None in direct mode.
    #[getter]
    fn profile_limits(&self) -> Option<(f64, f64)> {
        controller_call!(&self.inner, profiler).limits()
    }

    /// Retune the enabled profiler. Raises ValueError in direct mode.
    #[pyo3(signature = (*, max_velocity, max_acceleration))]
    fn configure_profile(&mut self, max_velocity: f64, max_acceleration: f64) -> PyResult<()> {
        controller_call!(&mut self.inner, profiler_mut).configure(max_velocity, max_acceleration)
    }

    /// Configured output slew, or None when disabled.
    #[getter]
    fn output_slew_config(&self) -> Option<PyRateLimiterConfig> {
        match &self.inner {
            ControllerState::NoSlew(_) | ControllerState::Feedforward(_) => None,
            ControllerState::Slew(controller) => Some(controller.output_slew_config().into()),
            ControllerState::FeedforwardSlew(controller) => {
                Some(controller.output_slew_config().into())
            }
        }
    }

    /// Retune the enabled slew limiter without resetting its last output.
    /// Raises ValueError when slew limiting is disabled.
    fn configure_output_slew(&mut self, config: PyRef<'_, PyRateLimiterConfig>) -> PyResult<()> {
        match &mut self.inner {
            ControllerState::NoSlew(_) | ControllerState::Feedforward(_) => {
                Err(PyValueError::new_err("controller has no output slew"))
            }
            ControllerState::Slew(controller) => controller
                .configure_output_slew(config.inner)
                .map_err(invalid_config),
            ControllerState::FeedforwardSlew(controller) => controller
                .configure_output_slew(config.inner)
                .map_err(invalid_config),
        }
    }

    #[setter]
    fn set_target(&mut self, target: f64) -> PyResult<()> {
        finite(target, "target")?;
        controller_call!(&mut self.inner, set_target, target);
        Ok(())
    }

    /// Retune the PID and optionally change amplitude bounds without stepping.
    /// Omit output_limits (or pass None) to keep the current bounds;
    /// pass (None, None) to remove both bounds.
    #[pyo3(signature = (config, *, output_limits=None))]
    fn configure(
        &mut self,
        config: PyRef<'_, PyPidConfig>,
        output_limits: Option<Limits>,
    ) -> PyResult<()> {
        let output_bounds = match output_limits {
            Some(limits) => bounds(limits)?,
            None => controller_call!(&self.inner, config).output_bounds,
        };
        controller_call!(
            &mut self.inner,
            configure,
            ControllerConfig {
                pid: config.inner,
                output_bounds,
            }
        )
        .map_err(invalid_config)
    }

    /// Initialize feedback history, target and previous output.
    /// If profiled, seed the reference at measurement with reference_velocity.
    /// This does not invoke feedforward or advance the reference.
    #[pyo3(signature = (target, measurement, previous_output=0.0, *, reference_velocity=0.0))]
    fn reset(
        &mut self,
        target: f64,
        measurement: f64,
        previous_output: f64,
        reference_velocity: f64,
    ) -> PyResult<()> {
        finite(target, "target")?;
        finite(measurement, "measurement")?;
        finite(previous_output, "previous_output")?;
        controller_call!(&self.inner, profiler).validate_reset_velocity(reference_velocity)?;
        controller_call!(
            &mut self.inner,
            reset_with_reference_velocity,
            target,
            measurement,
            previous_output,
            reference_velocity,
        );
        Ok(())
    }

    /// Advance one control cycle and return the adopted output command.
    /// dt must be positive and finite, in seconds. Invalid samples raise
    /// ValueError; a nonfinite command raises OverflowError. Feedforward
    /// exceptions propagate unchanged and the native state is not advanced
    /// on failure, but Python callback side effects cannot be undone.
    fn update(&mut self, measurement: f64, dt: f64) -> PyResult<f64> {
        finite(measurement, "measurement")?;
        positive_dt(dt)?;
        let mut next = self.inner.clone();
        let output = controller_call!(&mut next, update, measurement, dt);
        if let Some(error) = next.python_feedforward_mut().and_then(|ff| ff.error.take()) {
            return Err(error);
        }
        let output = checked_output(output)?;
        controller_call!(&next, profiler).validate_reference()?;
        self.inner = next;
        Ok(output)
    }

    /// Advance one control cycle, returning actual contributions and command.
    /// Feedforward is evaluated once, just as in update. Callback exceptions
    /// propagate unchanged; nonfinite returned contributions raise OverflowError.
    /// On failure native state is unchanged, but Python callback side effects
    /// cannot be undone.
    fn update_with_terms(&mut self, measurement: f64, dt: f64) -> PyResult<PyControlTerms> {
        finite(measurement, "measurement")?;
        positive_dt(dt)?;
        let mut next = self.inner.clone();
        let terms = controller_call!(&mut next, update_with_terms, measurement, dt);
        if let Some(error) = next.python_feedforward_mut().and_then(|ff| ff.error.take()) {
            return Err(error);
        }
        let terms = PyControlTerms::checked(terms)?;
        controller_call!(&next, profiler).validate_reference()?;
        self.inner = next;
        Ok(terms)
    }

    // A callable can capture its own Controller. Expose the Python reference
    // to the GC and release it on cycle collection.
    fn __traverse__(&self, visit: PyVisit<'_>) -> Result<(), PyTraverseError> {
        if let Some(callback) = self
            .inner
            .python_feedforward()
            .and_then(|ff| ff.callback.as_ref())
        {
            visit.call(callback.as_ref())?;
        }
        Ok(())
    }

    fn __clear__(&mut self) {
        if let Some(ff) = self.inner.python_feedforward_mut() {
            ff.callback = None;
        }
    }
}

#[pymodule]
fn _native(module: &Bound<'_, PyModule>) -> PyResult<()> {
    module.add_class::<PyAntiWindup>()?;
    module.add_class::<PyPidConfig>()?;
    module.add_class::<PyControlTerms>()?;
    module.add_class::<PyProfileReference>()?;
    module.add_class::<PyTrapezoidalProfiler>()?;
    module.add_class::<PyRateLimiterConfig>()?;
    module.add_class::<PyRateLimiter>()?;
    module.add_class::<PyPid>()?;
    module.add_class::<PyController>()?;
    Ok(())
}
