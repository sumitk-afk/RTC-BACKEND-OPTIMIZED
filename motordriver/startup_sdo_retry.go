package motordriver

import (
	"errors"
	"fmt"
	"syscall"
	"time"
)

// Keep communication errors distinct from drive-provided CoE aborts.
// An unsuccessful read must never manufacture a valid zero value.
type sdoReadError struct {
	position int
	index    uint16
	subindex uint8
	ret      int
	abort    uint32
}

func (e *sdoReadError) Error() string {
	return fmt.Sprintf("sdo_upload slave=%d object=0x%04X:%02X failed ret=%d abort=0x%08X: %v",
		e.position, e.index, e.subindex, e.ret, e.abort, syscall.Errno(-e.ret))
}

var errStartupStatusNotReady = errors.New("startup statusword not ready")

const startupSDOReadAttempts = 5

// Retry only reads with transient local errors, or a transitional startup
// statusword. A CoE abort is not a transient local error.
func startupSDOReadRetryable(err error) bool {
	if errors.Is(err, errStartupStatusNotReady) {
		return true
	}
	var e *sdoReadError
	if !errors.As(err, &e) || e.abort != 0 {
		return false
	}
	return e.ret == -int(syscall.EINTR) || e.ret == -int(syscall.EIO)
}

// Bounded attempt count; the existing startup watchdog is the outer bound
// for native calls that themselves block. Never use this for writes.
func retryStartupSDORead(read func() error, sleep func(time.Duration), onRetry func(int, error)) error {
	delays := [...]time.Duration{50, 75, 125, 200}
	for attempt := 1; ; attempt++ {
		err := read()
		if err == nil || attempt >= startupSDOReadAttempts || !startupSDOReadRetryable(err) {
			return err
		}
		if onRetry != nil {
			onRetry(attempt, err)
		}
		sleep(delays[attempt-1] * time.Millisecond)
	}
}
