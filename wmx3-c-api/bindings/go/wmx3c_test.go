package wmx3c

import (
	"errors"
	"sync"
	"testing"
)

func TestABI(t *testing.T) {
	if got := ABIVersion(); got != 1 {
		t.Fatalf("ABI %d", got)
	}
	msg, err := ErrorMessage(int32(WaitTimeout))
	if err != nil || msg == "" {
		t.Fatalf("%q: %v", msg, err)
	}
}
func TestNativeError(t *testing.T) {
	err := check(65616)
	var code Error
	if !errors.Is(err, WaitTimeout) || !errors.As(err, &code) || int32(code) != 65616 {
		t.Fatal(err)
	}
}
func TestInvalidArguments(t *testing.T) {
	for _, dir := range []string{"", "a\x00b", "\xff"} {
		if _, err := Open(dir, Options{}); err != InvalidArgument {
			t.Fatal(err)
		}
	}
	var d Device
	if _, _, err := d.LogRead(nil); err != InvalidArgument {
		t.Fatal(err)
	}
}
func TestClosedDevice(t *testing.T) {
	d := &Device{calls: make(chan request), done: make(chan struct{})}
	close(d.done)
	var wg sync.WaitGroup
	for i := 0; i < 10; i++ {
		wg.Add(1)
		go func() {
			defer wg.Done()
			if _, err := d.GetAxisStatus(0); err != ErrClosed {
				t.Error(err)
			}
			if err := d.Close(); err != ErrClosed {
				t.Error(err)
			}
		}()
	}
	wg.Wait()
}
