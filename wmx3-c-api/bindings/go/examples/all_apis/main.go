// Run only on an idle, dedicated Simulation engine.
package main

import (
	"errors"
	"fmt"
	w "github.com/martoteko/samples/wmx3-c-api/bindings/go"
	"math"
	"os"
	"time"
)

const axis = 1
const timeout = 5000

var profile = w.Profile{Velocity: 1000, Acceleration: 10000, Deceleration: 10000}

func until(d *w.Device, label string, ready func(w.AxisStatus) bool) (w.AxisStatus, error) {
	for deadline := time.Now().Add(time.Second); time.Now().Before(deadline); {
		time.Sleep(5 * time.Millisecond)
		s, err := d.GetAxisStatus(axis)
		if err != nil || ready(s) {
			return s, err
		}
	}
	return w.AxisStatus{}, fmt.Errorf("timeout waiting for %s", label)
}
func position(d *w.Device, p float64) error {
	_, err := until(d, "position", func(s w.AxisStatus) bool { return s.OpState == w.AxisIdle && math.Abs(s.CommandPosition-p) < 1e-6 })
	return err
}
func digitalIO(d *w.Device) (err error) {
	b, err := d.ReadInputByte(0)
	if err != nil {
		return err
	}
	bit, err := d.ReadInputBit(0, 0)
	if err != nil {
		return err
	}
	if bit != (b&1 != 0) {
		return errors.New("input mismatch")
	}
	saved, err := d.ReadOutputByte(0)
	if err != nil {
		return err
	}
	defer func() { err = errors.Join(err, d.WriteOutputByte(0, saved)) }()
	if err = d.WriteOutputByte(0, 0x40); err != nil {
		return err
	}
	if err = d.WriteOutputBit(0, 2, true); err != nil {
		return err
	}
	for i := 0; i < 200; i++ {
		time.Sleep(5 * time.Millisecond)
		out, err := d.ReadOutputByte(0)
		if err != nil {
			return err
		}
		on, err := d.ReadOutputBit(0, 2)
		if err != nil {
			return err
		}
		if out == 0x44 && on {
			return nil
		}
	}
	return errors.New("output mismatch")
}
func recordMove(d *w.Device, start float64) (err error) {
	if err = d.LogStart(0, axis); err != nil {
		return err
	}
	defer func() { err = errors.Join(err, d.LogClose()) }()
	if err = d.MoveRelative(axis, 200, profile); err != nil {
		return err
	}
	deadline := time.Now().Add(5 * time.Second)
	buf := make([]w.LogSample, 100)
	var previous int64
	total := 0
	for stopped := false; !stopped; {
		// Short timeouts leave motion active. Drain the log before waiting again.
		switch e := d.Wait(axis, 20); e {
		case nil:
			if err = d.LogStop(); err != nil {
				return err
			}
			stopped = true
		case w.WaitTimeout:
		default:
			return e
		}
		for {
			if time.Now().After(deadline) {
				return errors.New("log timeout")
			}
			n, overflow, e := d.LogRead(buf)
			if e != nil {
				return e
			}
			if overflow {
				return errors.New("log overflow")
			}
			if n == 0 {
				break
			}
			for _, s := range buf[:n] {
				if total != 0 && s.Cycle != previous+1 {
					return errors.New("missing log cycle")
				}
				previous = s.Cycle
				total++
			}
		}
	}
	if total == 0 {
		return errors.New("empty log")
	}
	fmt.Printf("%d consecutive samples\n", total)
	return position(d, start+200)
}
func motion(d *w.Device) (err error) {
	defer func() {
		if err != nil {
			err = errors.Join(err, d.Stop(axis), d.Wait(axis, timeout))
		}
		err = errors.Join(err, d.SetServo(axis, false, timeout))
	}()
	if err = d.ClearAxisAlarm(axis); err != nil {
		return err
	}
	if err = d.ClearAmpAlarm(axis); err != nil {
		return err
	}
	if err = d.SetServo(axis, true, timeout); err != nil {
		return err
	}
	if _, err = until(d, "servo", func(s w.AxisStatus) bool { return s.ServoOn && !s.AmpAlarm }); err != nil {
		return err
	}
	if err = d.Home(axis); err != nil {
		return err
	}
	if err = d.Wait(axis, timeout); err != nil {
		return err
	}
	home, err := until(d, "home", func(s w.AxisStatus) bool { return s.HomeDone && s.HomeError == 0 && s.OpState == w.AxisIdle })
	if err != nil {
		return err
	}
	if err = recordMove(d, home.CommandPosition); err != nil {
		return err
	}
	reverse := profile
	reverse.Velocity = -200
	if err = d.Jog(axis, reverse); err != nil {
		return err
	}
	if _, err = until(d, "jog", func(s w.AxisStatus) bool { return s.CommandVelocity < 0 }); err != nil {
		return err
	}
	if err = d.Stop(axis); err != nil {
		return err
	}
	if err = d.Wait(axis, timeout); err != nil {
		return err
	}
	if err = d.MoveAbsolute(axis, home.CommandPosition, profile); err != nil {
		return err
	}
	time.Sleep(5 * time.Millisecond)
	if err = d.Pause(axis); err != nil {
		return err
	}
	if _, err = until(d, "pause", func(s w.AxisStatus) bool { return s.MotionPaused && s.CommandVelocity == 0 }); err != nil {
		return err
	}
	if err = d.Resume(axis); err != nil {
		return err
	}
	if err = d.Wait(axis, timeout); err != nil {
		return err
	}
	return position(d, home.CommandPosition)
}
func run(dir string) (err error) {
	msg, err := w.ErrorMessage(int32(w.WaitTimeout))
	if err != nil {
		return err
	}
	fmt.Printf("ABI %d, timeout: %s\n", w.ABIVersion(), msg)
	d, err := w.Open(dir, w.Options{})
	if err != nil {
		return err
	}
	defer func() { err = errors.Join(err, d.Close()) }()
	s, _, err := d.GetStatus(nil)
	if err != nil {
		return err
	}
	if s.EngineState == w.EngineCommunicating {
		return errors.New("already communicating")
	}
	defer func() { err = errors.Join(err, d.StopCommunication(timeout)) }()
	if err = d.StartCommunication(timeout); err != nil {
		return err
	}
	s, axes, err := d.GetStatus([]uint32{axis, 0})
	if err != nil {
		return err
	}
	if s.EngineState != w.EngineCommunicating || s.EmergencyStop || axes[0].ServoOn || axes[0].OpState != w.AxisIdle {
		return errors.New("unexpected initial state")
	}
	if err = digitalIO(d); err != nil {
		return err
	}
	return motion(d)
}
func main() {
	if len(os.Args) != 2 {
		fmt.Fprintln(os.Stderr, "usage: all_apis SDK_DIR")
		os.Exit(2)
	}
	if err := run(os.Args[1]); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	fmt.Println("PASS")
}
