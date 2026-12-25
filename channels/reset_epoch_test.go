package channels

import (
	"testing"
	"time"
)

func TestResetEpochInvalidatesOldRequests(t *testing.T) {
	EndReset()
	t.Cleanup(EndReset)
	start := ResetStamp()
	if !BeginReset() || !ResetActive() {
		t.Fatal("reset gate did not close")
	}
	if BeginReset() {
		t.Fatal("duplicate reset acquired gate")
	}
	EndReset()
	if ResetActive() || ResetStamp() == start {
		t.Fatal("old request became valid again after reset")
	}
}

func TestProgramCompletionCancelledBeforeWait(t *testing.T) {
	OpenWaitChannel()
	done := make(chan bool, 1)
	go func() { done <- WaitProgramCompletion(func() bool { return true }) }()
	select {
	case ok := <-done:
		if ok {
			t.Fatal("cancellation was reported as completion")
		}
	case <-time.After(time.Second):
		t.Fatal("cancelled wait did not return")
	}
}
