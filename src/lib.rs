use pidstack::{
    AntiWindup, ConfigError, Controller, ControllerConfig, NoFeedforward, Pid, PidConfig, Range,
    RateLimiter,
};
use pyo3::exceptions::{PyOverflowError, PyValueError};
use pyo3::prelude::*;

mod profile;
use profile::{OptionalProfiler, PyProfileReference, PyTrapezoidalProfiler};
mod slew;
use slew::{PyRateLimiter, PyRateLimiterConfig};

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

    #[getter]
    fn kp(&self) -> f64 {
        self.inner.kp
    }

    #[getter]
    fn ki(&self) -> f64 {
        self.inner.ki
    }

    #[getter]
    fn kd(&self) -> f64 {
        self.inner.kd
    }

    #[getter]
    fn beta(&self) -> f64 {
        self.inner.beta
    }

    #[getter]
    fn gamma(&self) -> f64 {
        self.inner.gamma
    }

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

    #[getter]
    fn config(&self) -> PyPidConfig {
        PyPidConfig {
            inner: self.inner.config(),
        }
    }

    #[getter]
    fn anti_windup(&self) -> PyAntiWindup {
        self.inner.anti_windup().into()
    }

    fn configure(&mut self, config: PyRef<'_, PyPidConfig>) -> PyResult<()> {
        self.inner.configure(config.inner).map_err(invalid_config)
    }

    fn reset(&mut self, target: f64, measurement: f64) -> PyResult<()> {
        finite(target, "target")?;
        finite(measurement, "measurement")?;
        self.inner.reset(target, measurement);
        Ok(())
    }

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
}

// OutputSlew is sealed by the Rust library. Python chooses between just two
// controller types at runtime; OptionalProfiler keeps the reference axis shared.
#[derive(Clone, Copy)]
enum ControllerState {
    NoSlew(Controller<f64, OptionalProfiler>),
    Slew(Controller<f64, OptionalProfiler, NoFeedforward, RateLimiter<f64>>),
}

macro_rules! controller_call {
    ($state:expr, $method:ident $(, $args:expr)* $(,)?) => {
        match $state {
            ControllerState::NoSlew(controller) => controller.$method($($args),*),
            ControllerState::Slew(controller) => controller.$method($($args),*),
        }
    };
}

/// Controller with a held target, optional motion profile and command slew.
#[pyclass(name = "Controller", module = "pidstack")]
struct PyController {
    inner: ControllerState,
}

#[pymethods]
impl PyController {
    #[new]
    #[pyo3(signature = (config=None, *, output_limits=(None, None), anti_windup=PyAntiWindup::None, profiler=None, output_slew=None))]
    fn new(
        config: Option<PyRef<'_, PyPidConfig>>,
        output_limits: Limits,
        anti_windup: PyAntiWindup,
        profiler: Option<PyRef<'_, PyTrapezoidalProfiler>>,
        output_slew: Option<PyRef<'_, PyRateLimiterConfig>>,
    ) -> PyResult<Self> {
        let builder = Controller::builder(ControllerConfig {
            pid: config_or_default(config),
            output_bounds: bounds(output_limits)?,
        })
        .anti_windup(anti_windup.into())
        .profiler(OptionalProfiler::from_config(profiler.as_deref())?);
        let inner = match output_slew {
            None => ControllerState::NoSlew(builder.build().map_err(invalid_config)?),
            Some(config) => ControllerState::Slew(
                builder
                    .output_slew(config.inner)
                    .map_err(invalid_config)?
                    .build()
                    .map_err(invalid_config)?,
            ),
        };
        Ok(Self { inner })
    }

    #[getter]
    fn config(&self) -> PyPidConfig {
        PyPidConfig {
            inner: controller_call!(&self.inner, config).pid,
        }
    }

    #[getter]
    fn output_limits(&self) -> Limits {
        limits(controller_call!(&self.inner, config).output_bounds)
    }

    #[getter]
    fn anti_windup(&self) -> PyAntiWindup {
        controller_call!(&self.inner, anti_windup).into()
    }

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

    #[pyo3(signature = (*, max_velocity, max_acceleration))]
    fn configure_profile(&mut self, max_velocity: f64, max_acceleration: f64) -> PyResult<()> {
        controller_call!(&mut self.inner, profiler_mut).configure(max_velocity, max_acceleration)
    }

    /// Configured output slew, or None when disabled.
    #[getter]
    fn output_slew_config(&self) -> Option<PyRateLimiterConfig> {
        match &self.inner {
            ControllerState::NoSlew(_) => None,
            ControllerState::Slew(controller) => Some(controller.output_slew_config().into()),
        }
    }

    fn configure_output_slew(&mut self, config: PyRef<'_, PyRateLimiterConfig>) -> PyResult<()> {
        match &mut self.inner {
            ControllerState::NoSlew(_) => {
                Err(PyValueError::new_err("controller has no output slew"))
            }
            ControllerState::Slew(controller) => controller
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

    fn update(&mut self, measurement: f64, dt: f64) -> PyResult<f64> {
        finite(measurement, "measurement")?;
        positive_dt(dt)?;
        let mut next = self.inner;
        let output = checked_output(controller_call!(&mut next, update, measurement, dt))?;
        controller_call!(&next, profiler).validate_reference()?;
        self.inner = next;
        Ok(output)
    }
}

#[pymodule]
fn _native(module: &Bound<'_, PyModule>) -> PyResult<()> {
    module.add_class::<PyAntiWindup>()?;
    module.add_class::<PyPidConfig>()?;
    module.add_class::<PyProfileReference>()?;
    module.add_class::<PyTrapezoidalProfiler>()?;
    module.add_class::<PyRateLimiterConfig>()?;
    module.add_class::<PyRateLimiter>()?;
    module.add_class::<PyPid>()?;
    module.add_class::<PyController>()?;
    Ok(())
}
