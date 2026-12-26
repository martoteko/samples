package wmx3c

import (
	"context"
	"errors"
)

var ErrLogOverflow = errors.New("wmx3c: log overflow")

// Identity stays distinct even if a Recording is copied or closed late.
type recordingID struct{ axis uint32 }
type logState struct{ current *recordingID }

// Recording owns a single log until Close or successful StopCommunication.
// Keep using Device for motion commands. Do not mix in Device.Log* calls.
type Recording struct {
	device *Device
	id     *recordingID
}

// Record starts a log. Defer Close immediately after checking the error.
func (d *Device) Record(channel, axis uint32) (*Recording, error) {
	r := &Recording{device: d, id: &recordingID{axis: axis}}
	if err := d.logStart(channel, axis, r.id); err != nil {
		return nil, err
	}
	return r, nil
}

// Read fills dst and returns the valid sample count and overflow flag.
func (r *Recording) Read(dst []LogSample) (int, bool, error) {
	return r.device.logRead(context.Background(), r.id, dst)
}

// Stop stops collection, leaving buffered samples available for Read.
func (r *Recording) Stop() error { return r.device.logStop(context.Background(), r.id) }

// Close discards unread samples. It never stops the axis.
func (r *Recording) Close() error { return r.device.logClose(r.id) }

// WaitAndDrain waits for the recorded axis, stops collection on Idle and
// drains the final samples. Each batch borrows buf until consume returns.
// consume runs synchronously on the caller, outside the device worker.
// On failure or cancellation the caller remains responsible for Close and
// any necessary motion stop. Use one reader for the duration of this call.
func (r *Recording) WaitAndDrain(ctx context.Context, buf []LogSample, consume func([]LogSample) error) error {
	if r == nil || r.id == nil {
		return ErrClosed
	}
	if len(buf) == 0 || consume == nil {
		return InvalidArgument
	}
	drain := func() error {
		for {
			n, overflow, err := r.device.logRead(ctx, r.id, buf)
			if err != nil {
				return err
			}
			if overflow {
				return ErrLogOverflow
			}
			if n == 0 {
				return nil
			}
			if err := consume(buf[:n:n]); err != nil {
				return err
			}
		}
	}
	if err := pollIdle(ctx, r.id.axis, r.device.waitSlice, drain); err != nil {
		return err
	}
	if err := r.device.logStop(ctx, r.id); err != nil {
		return err
	}
	return drain()
}
