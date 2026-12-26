package main

import (
	"errors"
	"fmt"
	w "github.com/martoteko/samples/wmx3-c-api/bindings/go"
	"os"
)

func run(dir string) (err error) {
	d, err := w.Open(dir, w.Options{})
	if err != nil {
		return err
	}
	defer func() { err = errors.Join(err, d.Close()) }()
	s, err := d.GetAxisStatus(0)
	if err != nil {
		return err
	}
	fmt.Printf("axis 0 command=%g actual=%g\n", s.CommandPosition, s.ActualPosition)
	return nil
}
func main() {
	if len(os.Args) != 2 {
		fmt.Fprintln(os.Stderr, "usage: status SDK_DIR")
		os.Exit(2)
	}
	if err := run(os.Args[1]); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}
