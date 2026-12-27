//! Exclusive access to one memory log. Only the recording state can stop it.
use crate::{Device, Error, LogBatch, LogSample, Profile, Result, WAIT_TIMEOUT};
use std::time::Duration;

/// A successful idle wait or an expired polling interval. Neither stops motion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[must_use]
pub enum WaitOutcome {
    Idle,
    TimedOut,
}

fn timeout_ms(timeout: Duration) -> Result<u32> {
    // Round up to a whole millisecond. Zero and UINT32_MAX are reserved by the ABI.
    let ms = timeout.as_nanos().div_ceil(1_000_000);
    if ms == 0 || ms >= u128::from(u32::MAX) {
        return Err(Error::Native(-1)); // WMX3C_ERR_ARGUMENT, as for Device::wait
    }
    Ok(ms as u32)
}

/// Recording on a selected axis.
pub struct Recording {
    axis: u32,
}

/// Recording has stopped. Read until the returned slice is empty.
pub struct Draining;

/// A log borrows the device exclusively. Dropping the guard attempts to close
/// the log and discards unread data. It does not stop the axis.
///
/// ```compile_fail,E0499
/// # fn demo(d: &mut wmx3c::Device) -> wmx3c::Result<()> {
/// let log = d.record(0, 1)?;
/// let other = d.record(1, 1)?;
/// log.close()
/// # }
/// ```
///
/// ```compile_fail,E0505
/// # fn demo(mut d: wmx3c::Device) -> wmx3c::Result<()> {
/// let log = d.record(0, 1)?;
/// d.close()?;
/// log.close()
/// # }
/// ```
#[must_use = "dropping the guard immediately closes the log"]
pub struct Log<'a, State> {
    lease: Lease<'a>,
    state: State,
}

// Move the same cleanup obligation across the recording -> draining transition.
struct Lease<'a> {
    device: &'a mut Device,
    open: bool,
}

impl Drop for Lease<'_> {
    fn drop(&mut self) {
        if self.open {
            let _ = self.device.log_close();
        }
    }
}

impl Device {
    /// Start a scoped recording. The device remains borrowed until the log closes.
    pub fn record(&mut self, channel: u32, axis: u32) -> Result<Log<'_, Recording>> {
        self.log_start(channel, axis)?;
        Ok(Log {
            lease: Lease {
                device: self,
                open: true,
            },
            state: Recording { axis },
        })
    }

    /// Like [Device::wait], but report an ordinary polling timeout as a value.
    /// Positive fractions of a millisecond round up. Valid range is 1..=4294967294 ms.
    pub fn wait_for_idle(&mut self, axis: u32, timeout: Duration) -> Result<WaitOutcome> {
        match self.wait(axis, timeout_ms(timeout)?) {
            Ok(()) => Ok(WaitOutcome::Idle),
            Err(Error::Native(WAIT_TIMEOUT)) => Ok(WaitOutcome::TimedOut),
            Err(e) => Err(e),
        }
    }
}

impl<'a> Log<'a, Recording> {
    /// Move the recorded axis.
    pub fn move_relative(&mut self, distance: f64, profile: Profile) -> Result<()> {
        self.lease
            .device
            .move_relative(self.state.axis, distance, profile)
    }

    /// Wait on the recorded axis. On timeout the motion and recording continue.
    pub fn wait_for_idle(&mut self, timeout: Duration) -> Result<WaitOutcome> {
        self.lease.device.wait_for_idle(self.state.axis, timeout)
    }

    /// Request a decelerated stop of the recorded axis, leaving the log active.
    pub fn stop_motion(&mut self) -> Result<()> {
        self.lease.device.stop(self.state.axis)
    }

    /// Stop collecting samples, leaving buffered data available. On error,
    /// dropping the guard attempts cleanup before returning the original error.
    ///
    /// ```compile_fail,E0599
    /// # fn demo(d: &mut wmx3c::Device) -> wmx3c::Result<()> {
    /// let stopped = d.record(0, 1)?.stop()?;
    /// stopped.stop()?;
    /// Ok(())
    /// # }
    /// ```
    pub fn stop(self) -> Result<Log<'a, Draining>> {
        self.lease.device.log_stop()?;
        Ok(Log {
            lease: self.lease,
            state: Draining,
        })
    }
}

impl<State> Log<'_, State> {
    /// The samples borrow only the caller's buffer, not the guard.
    ///
    /// ```compile_fail,E0499
    /// # fn demo(d: &mut wmx3c::Device) -> wmx3c::Result<()> {
    /// let mut log = d.record(0, 1)?;
    /// let mut buf = [wmx3c::LogSample::default(); 16];
    /// let first = log.read(&mut buf)?;
    /// let second = log.read(&mut buf)?;
    /// assert_eq!(first.samples.len(), second.samples.len());
    /// log.close()
    /// # }
    /// ```
    pub fn read<'b>(&mut self, buffer: &'b mut [LogSample]) -> Result<LogBatch<'b>> {
        self.lease.device.log_read(buffer)
    }

    /// Discard any remaining samples and report cleanup errors. On failure the
    /// caller can retry with [Device::log_close] once the borrow ends.
    pub fn close(mut self) -> Result<()> {
        self.lease.open = false;
        self.lease.device.log_close()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn polling_interval_rounds_up_and_never_wraps() {
        let invalid = Err(Error::Native(-1));
        assert_eq!(timeout_ms(Duration::ZERO), invalid);
        assert_eq!(timeout_ms(Duration::from_nanos(1)), Ok(1));
        assert_eq!(timeout_ms(Duration::from_micros(1001)), Ok(2));
        let max = Duration::from_millis(u64::from(u32::MAX - 1));
        assert_eq!(timeout_ms(max), Ok(u32::MAX - 1));
        assert_eq!(timeout_ms(max + Duration::from_nanos(1)), invalid);
        assert_eq!(timeout_ms(Duration::MAX), invalid);
    }
}
