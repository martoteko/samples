package wmx3c

import (
	"context"
	"errors"
	"os"
	"testing"
	"time"
)

// Opt in only on an idle, dedicated Simulation engine. This test jogs axis 1.
func TestSimulation(t *testing.T) {
	if os.Getenv("WMX3C_GO_SIMULATION") != "1" {
		t.Skip("requires exclusive WMX3 Simulation")
	}
	const axis = 1
	must := func(err error) {
		t.Helper()
		if err != nil {
			t.Fatal(err)
		}
	}
	cleanup := func(err error) {
		t.Helper()
		if err != nil {
			t.Error(err)
		}
	}
	d, err := Open(os.Getenv("WMX3_ROOT"), Options{})
	must(err)
	defer func() { cleanup(d.Close()) }()
	status, _, err := d.GetStatus(nil)
	must(err)
	if status.EngineState == EngineCommunicating {
		t.Fatal("already communicating")
	}
	defer func() { cleanup(d.StopCommunication(5000)) }()
	must(d.StartCommunication(5000))
	status, axes, err := d.GetStatus([]uint32{axis})
	must(err)
	if status.EngineState != EngineCommunicating || status.EmergencyStop || axes[0].ServoOn || axes[0].OpState != AxisIdle {
		t.Fatal("expected idle simulation")
	}
	old, err := d.Record(0, axis)
	must(err)
	must(old.Close())
	log, err := d.Record(0, axis)
	must(err)
	defer func() { cleanup(log.Close()) }()
	must(old.Close())
	if err := old.Stop(); err != InvalidState {
		t.Fatalf("stale stop: %v", err)
	}
	if err := d.LogClose(); err != InvalidState {
		t.Fatalf("unowned close: %v", err)
	}
	must(log.Stop())
	_, _, err = log.Read(make([]LogSample, 8))
	must(err)
	must(log.Close())

	defer func() { cleanup(d.SetServo(axis, false, 5000)) }()
	must(d.SetServo(axis, true, 5000))
	moving := true
	defer func() {
		if moving {
			cleanup(d.Stop(axis))
			cleanup(d.Wait(axis, 5000))
		}
	}()
	must(d.Jog(axis, Profile{Velocity: 100, Acceleration: 10000, Deceleration: 10000}))
	// A consumer may re-enter Device. Its error must escape the drain,
	// release the channel via defer and leave motion under caller control.
	sentinel := errors.New("stop reading")
	readErr := func() (err error) {
		rec, err := d.Record(0, axis)
		if err != nil {
			return err
		}
		defer func() { err = errors.Join(err, rec.Close()) }()
		ctx, cancel := context.WithTimeout(context.Background(), time.Second)
		defer cancel()
		return rec.WaitAndDrain(ctx, make([]LogSample, 7), func(batch []LogSample) error {
			if len(batch) == 0 || cap(batch) != len(batch) {
				return errors.New("unexpected batch bounds")
			}
			if _, err := d.GetAxisStatus(axis); err != nil {
				return err
			}
			return sentinel
		})
	}()
	if !errors.Is(readErr, sentinel) {
		t.Fatal(readErr)
	}
	again, err := d.Record(0, axis)
	must(err)
	must(again.Close())

	ctx, cancel := context.WithTimeout(context.Background(), 75*time.Millisecond)
	defer cancel()
	if err := d.WaitContext(ctx, axis); !errors.Is(err, context.DeadlineExceeded) {
		t.Fatalf("jog wait: %v", err)
	}
	s, err := d.GetAxisStatus(axis)
	must(err)
	if s.CommandVelocity <= 0 {
		t.Fatal("canceling the wait should not stop motion")
	}

	// The waiting goroutine must yield the locked worker to Stop.
	ctx2, cancel2 := context.WithTimeout(context.Background(), 3*time.Second)
	defer cancel2()
	done := make(chan error, 1)
	go func() { done <- d.WaitContext(ctx2, axis) }()
	time.Sleep(50 * time.Millisecond)
	must(d.Stop(axis))
	must(<-done)
	moving = false
}
