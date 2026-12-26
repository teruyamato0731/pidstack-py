use crate::profile::ReferenceValue;
use pidstack::Feedforward;
use pyo3::exceptions::{PyOverflowError, PyRuntimeError, PyTypeError};
use pyo3::prelude::*;
use pyo3::types::PyFloat;
use std::sync::Arc;

// The callback is retained by the Controller. A separate error slot belongs
// to each speculative update, so callback failure never commits Rust state.
pub(super) struct PythonFeedforward {
    pub(super) callback: Option<Arc<Py<PyAny>>>,
    pub(super) error: Option<PyErr>,
}

impl PythonFeedforward {
    pub(super) fn new(py: Python<'_>, callback: Py<PyAny>) -> PyResult<Self> {
        if !callback.bind(py).is_callable() {
            return Err(PyTypeError::new_err("feedforward must be callable"));
        }
        Ok(Self {
            callback: Some(Arc::new(callback)),
            error: None,
        })
    }
}

impl Clone for PythonFeedforward {
    fn clone(&self) -> Self {
        Self {
            callback: self.callback.clone(),
            error: None,
        }
    }
}

impl Feedforward<f64, ReferenceValue> for PythonFeedforward {
    fn update(&mut self, reference: ReferenceValue, dt: f64) -> f64 {
        let result = Python::attach(|py| -> PyResult<f64> {
            let callback = self
                .callback
                .as_ref()
                .ok_or_else(|| PyRuntimeError::new_err("feedforward callback was cleared"))?;
            let reference = match reference {
                ReferenceValue::Direct(value) => PyFloat::new(py, value).unbind().into_any(),
                ReferenceValue::Profiled(sample) => {
                    if ![sample.position, sample.velocity, sample.acceleration]
                        .into_iter()
                        .all(f64::is_finite)
                    {
                        return Err(PyOverflowError::new_err("motion reference is not finite"));
                    }
                    Py::new(py, crate::profile::PyProfileReference::from(sample))?.into_any()
                }
            };
            let value = callback.bind(py).call1((reference, dt))?.extract::<f64>()?;
            if value.is_finite() {
                Ok(value)
            } else {
                Err(PyOverflowError::new_err(
                    "feedforward command is not finite",
                ))
            }
        });
        match result {
            Ok(value) => value,
            Err(error) => {
                self.error = Some(error);
                // The core requires a finite contribution. Its speculative
                // state will be discarded and the original exception returned.
                0.0
            }
        }
    }
}
