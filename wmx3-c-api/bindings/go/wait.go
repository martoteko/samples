package wmx3c

import (
	"context"
	"time"
)

const waitInterval = 20 * time.Millisecond

// WaitContext waits for Idle, releasing the device worker between native waits.
// Canceling the context does not stop motion. An in-flight SDK call must finish
// before this method returns. Use a deadline to bound the overall wait.
func (d *Device) WaitContext(ctx context.Context, axis uint32) error {
	return pollIdle(ctx, axis, d.waitSlice, nil)
}

func pollIdle(ctx context.Context, axis uint32, wait func(context.Context, uint32, uint32) error, onTimeout func() error) error {
	for {
		if err := ctx.Err(); err != nil {
			return err
		}
		interval := waitInterval
		if deadline, ok := ctx.Deadline(); ok {
			if remaining := time.Until(deadline); remaining <= 0 {
				return context.DeadlineExceeded
			} else if remaining < interval {
				interval = remaining
			}
		}
		// WMX3 requires a nonzero timeout in whole milliseconds.
		ms := uint32((interval + time.Millisecond - 1) / time.Millisecond)
		err := wait(ctx, axis, ms)
		if err != nil && err != WaitTimeout {
			return err
		}
		if canceled := ctx.Err(); canceled != nil {
			return canceled
		}
		if err == nil {
			return nil
		}
		if onTimeout != nil {
			if err := onTimeout(); err != nil {
				return err
			}
		}
	}
}
