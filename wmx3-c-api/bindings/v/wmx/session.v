module wmx

#include "session.h"

fn C.sim_open() int
fn C.sim_prepare() int
fn C.sim_record() int
fn C.sim_relative(distance f64) int
fn C.sim_poll(ms int) int
fn C.sim_drain() int
fn C.sim_stop_log() int
fn C.sim_return_home() int
fn C.sim_close() int

pub enum Wait {
	idle
	timed_out
}

pub fn decode(code int) !Wait {
	return match code {
		0 { Wait.idle }
		1 { Wait.timed_out }
		else { return error_with_code('wait failed', code) }
	}
}

pub fn poll() !Wait {
	return decode(C.sim_poll(20))
}

fn check(code int) ! {
	if code != 0 {
		return error_with_code('simulation error', code)
	}
}

pub fn open() ! {
	check(C.sim_open())!
}

pub fn prepare() ! {
	check(C.sim_prepare())!
}

pub fn record() ! {
	check(C.sim_record())!
}

pub fn relative(distance f64) ! {
	check(C.sim_relative(distance))!
}

pub fn drain() !int {
	n := C.sim_drain()
	if n < 0 {
		return error_with_code('log read failed', n)
	}
	return n
}

pub fn stop_log() ! {
	check(C.sim_stop_log())!
}

pub fn return_home() ! {
	check(C.sim_return_home())!
}

pub fn close() ! {
	check(C.sim_close())!
}
