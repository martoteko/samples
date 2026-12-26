// Package wmx3c wraps the WMX3 C ABI. Each device owns one locked OS thread.
package wmx3c

/*
#cgo CFLAGS: -I${SRCDIR}/../../include
#cgo linux LDFLAGS: -L${SRCDIR}/../../build -lwmx3c
#cgo windows LDFLAGS: -L${SRCDIR}/../../build/Release -lwmx3c
#include <stdlib.h>
#include "wmx3c.h"
*/
import "C"
import (
	"context"
	"errors"
	"fmt"
	"math"
	"runtime"
	"strings"
	"unicode/utf8"
	"unsafe"
)

type Error int32

const (
	InvalidState        Error = C.WMX3C_ERR_STATE
	WaitTimeout         Error = C.WMX3C_WAIT_TIMEOUT
	InvalidArgument     Error = C.WMX3C_ERR_ARGUMENT
	EngineCommunicating       = C.WMX3C_ENGINE_COMMUNICATING
	AxisIdle                  = C.WMX3C_AXIS_IDLE
)

var ErrClosed = errors.New("wmx3c: device closed")

func ABIVersion() uint32 { return uint32(C.wmx3c_abi_version()) }
func ErrorMessage(code int32) (string, error) {
	var buf [C.WMX3C_ERROR_CAPACITY]C.char
	if err := check(C.wmx3c_error_message(C.int32_t(code), &buf[0], C.uint32_t(len(buf)))); err != nil {
		return "", err
	}
	return C.GoString(&buf[0]), nil
}
func (e Error) Error() string {
	msg, _ := ErrorMessage(int32(e))
	return fmt.Sprintf("wmx3c (%d): %s", int32(e), msg)
}
func check(rc C.int32_t) error {
	if rc != 0 {
		return Error(rc)
	}
	return nil
}
func flag(on bool) C.uint32_t {
	if on {
		return 1
	}
	return 0
}

type Options struct {
	TimeoutMS     uint32 // Zero selects 5000 ms.
	AllowHardware bool
	KeepEngine    bool
}

type operation func(*C.wmx3c_device) C.int32_t
type request struct {
	ctx    context.Context
	run    operation // nil consumes the handle
	result chan error
}
type Device struct {
	calls chan request
	done  chan struct{}
	logs  *logState // Shared by Device copies. Only the locked worker accesses its fields.
}

// Open defaults to Simulation. Always call Close, even on error paths after Open succeeds.
func Open(dir string, opts Options) (*Device, error) {
	if ABIVersion() != C.WMX3C_ABI_VERSION {
		return nil, errors.New("wmx3c: incompatible ABI")
	}
	if dir == "" || strings.IndexByte(dir, 0) >= 0 || !utf8.ValidString(dir) {
		return nil, InvalidArgument
	}
	if opts.TimeoutMS == 0 {
		opts.TimeoutMS = 5000
	}
	var flags C.uint32_t
	if opts.AllowHardware {
		flags |= C.WMX3C_OPEN_ALLOW_HARDWARE
	}
	if opts.KeepEngine {
		flags |= C.WMX3C_OPEN_KEEP_ENGINE
	}
	path := C.CString(dir)
	defer C.free(unsafe.Pointer(path))
	d := &Device{calls: make(chan request), done: make(chan struct{}), logs: new(logState)}
	ready := make(chan error)
	go func() {
		runtime.LockOSThread()
		defer runtime.UnlockOSThread()
		defer close(d.done)
		var h *C.wmx3c_device
		err := check(C.wmx3c_open(path, flags, C.uint32_t(opts.TimeoutMS), &h))
		ready <- err
		if err != nil {
			return
		}
		for req := range d.calls {
			if err := req.ctx.Err(); err != nil {
				req.result <- err
				continue
			}
			if req.run == nil {
				req.result <- check(C.wmx3c_close(h))
				return
			}
			req.result <- check(req.run(h))
		}
	}()
	if err := <-ready; err != nil {
		return nil, err
	}
	return d, nil
}

func (d *Device) call(op operation) error {
	return d.callContext(context.Background(), op)
}

// Cancellation can withdraw a queued request. Once accepted, wait for the
// worker to finish using the caller's storage before returning.
func (d *Device) callContext(ctx context.Context, op operation) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	if d == nil || d.calls == nil {
		return ErrClosed
	}
	r := request{ctx: ctx, run: op, result: make(chan error)}
	select {
	case <-ctx.Done():
		return ctx.Err()
	case d.calls <- r:
		return <-r.result
	case <-d.done:
		return ErrClosed
	}
}

// Close consumes the handle even on native error. Stop motion and communication first.
func (d *Device) Close() error { return d.call(nil) }

type Profile struct{ Velocity, Acceleration, Deceleration float64 }

func (p Profile) native() *C.wmx3c_profile {
	return &C.wmx3c_profile{velocity: C.double(p.Velocity), acceleration: C.double(p.Acceleration), deceleration: C.double(p.Deceleration)}
}

type Status struct {
	Cycle         int64
	CycleTimeMs   float64
	EngineState   int32
	EmergencyStop bool
}

func fromStatus(s C.wmx3c_status) Status {
	return Status{
		Cycle:         int64(s.cycle),
		CycleTimeMs:   float64(s.cycle_time_ms),
		EngineState:   int32(s.engine_state),
		EmergencyStop: s.emergency_stop != 0,
	}
}

type AxisStatus struct {
	CommandPosition           float64
	ActualPosition            float64
	CommandVelocity           float64
	ActualVelocity            float64
	OpState                   int32
	DetailOpState             int32
	AmpAlarmCode              int32
	ServoOn                   bool
	ServoOffline              bool
	AmpAlarm                  bool
	FollowingErrorAlarm       bool
	EncoderDeltaOverflowAlarm bool
	HomeState                 int32
	HomeError                 int32
	HomeDone                  bool
	InPosition                bool
	CommandDistributionEnd    bool
	PositionSet               bool
	MotionComplete            bool
	MotionPaused              bool
}

func fromAxisStatus(s C.wmx3c_axis_status) AxisStatus {
	return AxisStatus{
		CommandPosition:           float64(s.command_position),
		ActualPosition:            float64(s.actual_position),
		CommandVelocity:           float64(s.command_velocity),
		ActualVelocity:            float64(s.actual_velocity),
		OpState:                   int32(s.op_state),
		DetailOpState:             int32(s.detail_op_state),
		AmpAlarmCode:              int32(s.amp_alarm_code),
		ServoOn:                   s.servo_on != 0,
		ServoOffline:              s.servo_offline != 0,
		AmpAlarm:                  s.amp_alarm != 0,
		FollowingErrorAlarm:       s.following_error_alarm != 0,
		EncoderDeltaOverflowAlarm: s.encoder_delta_overflow_alarm != 0,
		HomeState:                 int32(s.home_state),
		HomeError:                 int32(s.home_error),
		HomeDone:                  s.home_done != 0,
		InPosition:                s.in_position != 0,
		CommandDistributionEnd:    s.command_distribution_end != 0,
		PositionSet:               s.position_set != 0,
		MotionComplete:            s.motion_complete != 0,
		MotionPaused:              s.motion_paused != 0,
	}
}

type LogSample struct {
	Cycle           int64
	CommandPosition float64
	ActualPosition  float64
	CommandVelocity float64
	ActualVelocity  float64
	OpState         int32
	DetailOpState   int32
}

func fromLogSample(s C.wmx3c_log_sample) LogSample {
	return LogSample{
		Cycle:           int64(s.cycle),
		CommandPosition: float64(s.command_position),
		ActualPosition:  float64(s.actual_position),
		CommandVelocity: float64(s.command_velocity),
		ActualVelocity:  float64(s.actual_velocity),
		OpState:         int32(s.op_state),
		DetailOpState:   int32(s.detail_op_state),
	}
}

func (d *Device) StartCommunication(timeoutMS uint32) error {
	return d.call(func(h *C.wmx3c_device) C.int32_t { return C.wmx3c_start_communication(h, C.uint32_t(timeoutMS)) })
}

func (d *Device) StopCommunication(timeoutMS uint32) error {
	return d.call(func(h *C.wmx3c_device) C.int32_t {
		rc := C.wmx3c_stop_communication(h, C.uint32_t(timeoutMS))
		if rc == 0 {
			d.logs.current = nil
		}
		return rc
	})
}

func (d *Device) SetServo(axis uint32, on bool, timeoutMS uint32) error {
	return d.call(func(h *C.wmx3c_device) C.int32_t {
		return C.wmx3c_set_servo(h, C.uint32_t(axis), C.uint32_t(flag(on)), C.uint32_t(timeoutMS))
	})
}

func (d *Device) ClearAxisAlarm(axis uint32) error {
	return d.call(func(h *C.wmx3c_device) C.int32_t { return C.wmx3c_clear_axis_alarm(h, C.uint32_t(axis)) })
}

func (d *Device) ClearAmpAlarm(axis uint32) error {
	return d.call(func(h *C.wmx3c_device) C.int32_t { return C.wmx3c_clear_amp_alarm(h, C.uint32_t(axis)) })
}

func (d *Device) Home(axis uint32) error {
	return d.call(func(h *C.wmx3c_device) C.int32_t { return C.wmx3c_home(h, C.uint32_t(axis)) })
}

func (d *Device) MoveAbsolute(axis uint32, target float64, profile Profile) error {
	return d.call(func(h *C.wmx3c_device) C.int32_t {
		return C.wmx3c_move_absolute(h, C.uint32_t(axis), C.double(target), profile.native())
	})
}

func (d *Device) MoveRelative(axis uint32, distance float64, profile Profile) error {
	return d.call(func(h *C.wmx3c_device) C.int32_t {
		return C.wmx3c_move_relative(h, C.uint32_t(axis), C.double(distance), profile.native())
	})
}

func (d *Device) Jog(axis uint32, profile Profile) error {
	return d.call(func(h *C.wmx3c_device) C.int32_t { return C.wmx3c_jog(h, C.uint32_t(axis), profile.native()) })
}

func (d *Device) Pause(axis uint32) error {
	return d.call(func(h *C.wmx3c_device) C.int32_t { return C.wmx3c_pause(h, C.uint32_t(axis)) })
}

func (d *Device) Resume(axis uint32) error {
	return d.call(func(h *C.wmx3c_device) C.int32_t { return C.wmx3c_resume(h, C.uint32_t(axis)) })
}

func (d *Device) Stop(axis uint32) error {
	return d.call(func(h *C.wmx3c_device) C.int32_t { return C.wmx3c_stop(h, C.uint32_t(axis)) })
}

// Wait blocks the device worker for one native wait. Use WaitContext to
// allow other operations between short waits.
func (d *Device) Wait(axis uint32, timeoutMS uint32) error {
	return d.waitSlice(context.Background(), axis, timeoutMS)
}

func (d *Device) ReadInputBit(address uint32, bit uint32) (bool, error) {
	var out C.uint8_t
	err := d.call(func(h *C.wmx3c_device) C.int32_t {
		return C.wmx3c_read_input_bit(h, C.uint32_t(address), C.uint32_t(bit), &out)
	})
	return out != 0, err
}

func (d *Device) ReadOutputBit(address uint32, bit uint32) (bool, error) {
	var out C.uint8_t
	err := d.call(func(h *C.wmx3c_device) C.int32_t {
		return C.wmx3c_read_output_bit(h, C.uint32_t(address), C.uint32_t(bit), &out)
	})
	return out != 0, err
}

func (d *Device) WriteOutputBit(address uint32, bit uint32, value bool) error {
	return d.call(func(h *C.wmx3c_device) C.int32_t {
		return C.wmx3c_write_output_bit(h, C.uint32_t(address), C.uint32_t(bit), C.uint8_t(flag(value)))
	})
}

func (d *Device) ReadInputByte(address uint32) (byte, error) {
	var out C.uint8_t
	err := d.call(func(h *C.wmx3c_device) C.int32_t { return C.wmx3c_read_input_byte(h, C.uint32_t(address), &out) })
	return byte(out), err
}

func (d *Device) ReadOutputByte(address uint32) (byte, error) {
	var out C.uint8_t
	err := d.call(func(h *C.wmx3c_device) C.int32_t { return C.wmx3c_read_output_byte(h, C.uint32_t(address), &out) })
	return byte(out), err
}

func (d *Device) WriteOutputByte(address uint32, value byte) error {
	return d.call(func(h *C.wmx3c_device) C.int32_t {
		return C.wmx3c_write_output_byte(h, C.uint32_t(address), C.uint8_t(value))
	})
}

func (d *Device) LogStart(channel uint32, axis uint32) error {
	return d.logStart(channel, axis, nil)
}

func (d *Device) logStart(channel, axis uint32, owner *recordingID) error {
	return d.call(func(h *C.wmx3c_device) C.int32_t {
		rc := C.wmx3c_log_start(h, C.uint32_t(channel), C.uint32_t(axis))
		if rc == 0 {
			d.logs.current = owner
		}
		return rc
	})
}

func (d *Device) LogStop() error {
	return d.logStop(context.Background(), nil)
}

func (d *Device) logStop(ctx context.Context, owner *recordingID) error {
	return d.callContext(ctx, func(h *C.wmx3c_device) C.int32_t {
		if d.logs.current != owner {
			return C.WMX3C_ERR_STATE
		}
		return C.wmx3c_log_stop(h)
	})
}

func (d *Device) LogClose() error {
	return d.logClose(nil)
}

func (d *Device) logClose(owner *recordingID) error {
	return d.call(func(h *C.wmx3c_device) C.int32_t {
		if d.logs.current != owner {
			// A deferred Close must not release a newer recording.
			if owner != nil {
				return 0
			}
			return C.WMX3C_ERR_STATE
		}
		rc := C.wmx3c_log_close(h)
		if rc == 0 {
			d.logs.current = nil
		}
		return rc
	})
}

// GetStatus returns a single snapshot with axes in the requested order.
func (d *Device) GetStatus(axes []uint32) (Status, []AxisStatus, error) {
	if len(axes) > math.MaxUint32 {
		return Status{}, nil, InvalidArgument
	}
	var s C.wmx3c_status
	raw := make([]C.wmx3c_axis_status, len(axes))
	ids := make([]C.uint32_t, len(axes))
	for i, v := range axes {
		ids[i] = C.uint32_t(v)
	}
	err := d.call(func(h *C.wmx3c_device) C.int32_t {
		return C.wmx3c_get_status(h, &s, first(ids), C.uint32_t(len(ids)), first(raw))
	})
	if err != nil {
		return Status{}, nil, err
	}
	out := make([]AxisStatus, len(raw))
	for i, v := range raw {
		out[i] = fromAxisStatus(v)
	}
	return fromStatus(s), out, nil
}
func first[T any](s []T) *T {
	if len(s) == 0 {
		return nil
	}
	return &s[0]
}

func (d *Device) GetAxisStatus(axis uint32) (AxisStatus, error) {
	var s C.wmx3c_axis_status
	err := d.call(func(h *C.wmx3c_device) C.int32_t { return C.wmx3c_get_axis_status(h, C.uint32_t(axis), &s) })
	if err != nil {
		return AxisStatus{}, err
	}
	return fromAxisStatus(s), nil
}

// LogRead fills dst and returns the number of valid samples and the overflow flag.
func (d *Device) LogRead(dst []LogSample) (int, bool, error) {
	return d.logRead(context.Background(), nil, dst)
}

func (d *Device) logRead(ctx context.Context, owner *recordingID, dst []LogSample) (int, bool, error) {
	if len(dst) == 0 || len(dst) > math.MaxUint32 {
		return 0, false, InvalidArgument
	}
	raw := make([]C.wmx3c_log_sample, len(dst))
	var count, overflow C.uint32_t
	err := d.callContext(ctx, func(h *C.wmx3c_device) C.int32_t {
		if d.logs.current != owner {
			return C.WMX3C_ERR_STATE
		}
		return C.wmx3c_log_read(h, &raw[0], C.uint32_t(len(raw)), &count, &overflow)
	})
	if err != nil {
		return 0, false, err
	}
	for i, v := range raw[:count] {
		dst[i] = fromLogSample(v)
	}
	return int(count), overflow != 0, nil
}

func (d *Device) waitSlice(ctx context.Context, axis, ms uint32) error {
	return d.callContext(ctx, func(h *C.wmx3c_device) C.int32_t {
		return C.wmx3c_wait(h, C.uint32_t(axis), C.uint32_t(ms))
	})
}
