package motordriver

import (
	"errors"
	"fmt"
	"syscall"
	"testing"
	"time"
)

func TestStartupSDOReadRetry(t *testing.T) {
	interrupted := &sdoReadError{ret: -int(syscall.EINTR)}
	ioError := &sdoReadError{ret: -int(syscall.EIO)}
	abort := &sdoReadError{ret: -int(syscall.EIO), abort: 0x06020000}
	notReady := fmt.Errorf("%w: sw=0x0000", errStartupStatusNotReady)
	other := errors.New("not a transient SDO failure")
	for _, tc := range []struct {
		name      string
		outcomes  []error
		wantCalls int
		wantErr   error
	}{
		{"first success", []error{nil}, 1, nil},
		{"interrupted then success", []error{interrupted, nil}, 2, nil},
		{"io and transitional state recover", []error{ioError, notReady, nil}, 3, nil},
		{"persistent interruption", []error{interrupted}, 5, interrupted},
		{"persistent unknown status", []error{notReady}, 5, notReady},
		{"device abort is terminal", []error{abort}, 1, abort},
		{"unrelated error is terminal", []error{other}, 1, other},
		{"abort after retry is terminal", []error{interrupted, abort}, 2, abort},
	} {
		t.Run(tc.name, func(t *testing.T) {
			calls, sleeps, logs := 0, 0, 0
			err := retryStartupSDORead(func() error {
				n := calls
				calls++
				if n >= len(tc.outcomes) {
					n = len(tc.outcomes) - 1
				}
				return tc.outcomes[n]
			}, func(d time.Duration) {
				if d <= 0 {
					t.Fatal("retry must have positive delay")
				}
				sleeps++
			}, func(attempt int, err error) {
				logs++
				if attempt != logs || err == nil {
					t.Fatal("incorrect retry notification")
				}
			})
			if err != tc.wantErr || calls != tc.wantCalls || sleeps != calls-1 || logs != sleeps {
				t.Fatalf("err=%v calls=%d sleeps=%d logs=%d; want err=%v calls=%d", err, calls, sleeps, logs, tc.wantErr, tc.wantCalls)
			}
		})
	}
}
