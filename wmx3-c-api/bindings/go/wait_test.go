package wmx3c

import (
	"context"
	"errors"
	"testing"
	"time"
)

func TestPollIdle(t *testing.T) {
	calls, drains := 0, 0
	err := pollIdle(context.Background(), 1, func(_ context.Context, axis, ms uint32) error {
		calls++
		if axis != 1 || ms != 20 {
			t.Fatalf("axis=%d timeout=%d", axis, ms)
		}
		if calls < 3 {
			return WaitTimeout
		}
		return nil
	}, func() error { drains++; return nil })
	if err != nil || calls != 3 || drains != 2 {
		t.Fatalf("calls=%d drains=%d err=%v", calls, drains, err)
	}
}

func TestPollCanceledDuringWait(t *testing.T) {
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	err := pollIdle(ctx, 0, func(context.Context, uint32, uint32) error {
		cancel()
		return WaitTimeout
	}, func() error { t.Fatal("drain after cancellation"); return nil })
	if !errors.Is(err, context.Canceled) {
		t.Fatal(err)
	}
}

func TestWaitContextWhileWorkerBusy(t *testing.T) {
	// With no receiver the send cannot complete. Cancellation must still return.
	d := &Device{calls: make(chan request), done: make(chan struct{})}
	ctx, cancel := context.WithTimeout(context.Background(), 10*time.Millisecond)
	defer cancel()
	if err := d.WaitContext(ctx, 1); !errors.Is(err, context.DeadlineExceeded) {
		t.Fatal(err)
	}
	close(d.done)
	if err := d.WaitContext(context.Background(), 1); err != ErrClosed {
		t.Fatal(err)
	}
}

func TestPollPropagatesErrors(t *testing.T) {
	sentinel := errors.New("consumer")
	for _, want := range []error{InvalidArgument, sentinel} {
		err := pollIdle(context.Background(), 1, func(context.Context, uint32, uint32) error {
			if want == sentinel {
				return WaitTimeout
			}
			return InvalidArgument
		}, func() error { return sentinel })
		if err != want {
			t.Fatal(err)
		}
	}
}

func TestRecordingArguments(t *testing.T) {
	var log Recording
	if err := log.WaitAndDrain(context.Background(), nil, nil); err != ErrClosed {
		t.Fatal(err)
	}
	log.id = &recordingID{}
	if err := log.WaitAndDrain(context.Background(), make([]LogSample, 1), nil); err != InvalidArgument {
		t.Fatal(err)
	}
	if err := log.WaitAndDrain(context.Background(), nil, func([]LogSample) error { return nil }); err != InvalidArgument {
		t.Fatal(err)
	}
}
