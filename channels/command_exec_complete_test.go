//go:build unit

package channels

import (
	"testing"
	"time"
)

// resetCmdState resets all command-exec globals to a clean baseline.
// Called at the start of every test that touches these globals.
func resetCmdState() {
	isChannelOpen = false
	isSingleModeOpen = false
	// Drain stale messages
	for len(CommandExecStatusChannel) > 0 {
		<-CommandExecStatusChannel
	}
	// Drain buffered SingleModeChannel
	for len(SingleModeChannel) > 0 {
		<-SingleModeChannel
	}
}

// ─── OpenWaitChannel ─────────────────────────────────────────────────────────

func TestOpenWaitChannel_SetsChannelOpen(t *testing.T) {
	resetCmdState()
	OpenWaitChannel()
	if !isChannelOpen {
		t.Error("expected isChannelOpen = true after OpenWaitChannel()")
	}
}

// ─── WaitTillCmdComplete ─────────────────────────────────────────────────────

func TestWaitTillCmdComplete_WhenNotOpen_ReturnsImmediately(t *testing.T) {
	resetCmdState()
	// isChannelOpen=false — WaitTillCmdComplete must return without blocking
	done := make(chan struct{})
	go func() { WaitTillCmdComplete(); close(done) }()
	select {
	case <-done:
	case <-time.After(300 * time.Millisecond):
		t.Fatal("WaitTillCmdComplete blocked when isChannelOpen=false")
	}
}

func TestWaitTillCmdComplete_ResetsFlag(t *testing.T) {
	resetCmdState()
	OpenWaitChannel()
	// Send the completion signal before calling Wait so it never blocks
	CommandExecStatusChannel <- CommandExecStatus{Completed: true}
	WaitTillCmdComplete()
	if isChannelOpen {
		t.Error("isChannelOpen should be false after WaitTillCmdComplete")
	}
}

// ─── NotifyCmdComplete ───────────────────────────────────────────────────────

func TestNotifyCmdComplete_WhenNotOpen_IsNoOp(t *testing.T) {
	resetCmdState()
	// Should return immediately without sending anything
	NotifyCmdComplete()
	if len(CommandExecStatusChannel) != 0 {
		t.Error("NotifyCmdComplete should not send when isChannelOpen=false")
	}
}

func TestNotifyCmdComplete_WhenOpen_SendsAndClosesFlag(t *testing.T) {
	resetCmdState()
	OpenWaitChannel()
	NotifyCmdComplete()
	if isChannelOpen {
		t.Error("isChannelOpen should be false after NotifyCmdComplete")
	}
	if len(CommandExecStatusChannel) != 1 {
		t.Error("expected one message on CommandExecStatusChannel")
	}
	// drain
	<-CommandExecStatusChannel
}

// ─── Full round-trip ─────────────────────────────────────────────────────────

func TestCmdComplete_RoundTrip(t *testing.T) {
	resetCmdState()
	OpenWaitChannel()

	done := make(chan struct{})
	go func() {
		WaitTillCmdComplete()
		close(done)
	}()

	// Give goroutine time to reach the channel receive
	time.Sleep(20 * time.Millisecond)
	NotifyCmdComplete()

	select {
	case <-done:
	case <-time.After(500 * time.Millisecond):
		t.Fatal("WaitTillCmdComplete did not unblock after NotifyCmdComplete")
	}
}

func TestCmdComplete_MultipleRoundTrips(t *testing.T) {
	for i := 0; i < 5; i++ {
		resetCmdState()
		OpenWaitChannel()
		done := make(chan struct{})
		go func() {
			WaitTillCmdComplete()
			close(done)
		}()
		time.Sleep(10 * time.Millisecond)
		NotifyCmdComplete()
		select {
		case <-done:
		case <-time.After(500 * time.Millisecond):
			t.Fatalf("round trip %d: WaitTillCmdComplete did not unblock", i)
		}
	}
}

// ─── OpenSingleModeChannel ───────────────────────────────────────────────────

func TestOpenSingleModeChannel_SetsFlag(t *testing.T) {
	resetCmdState()
	OpenSingleModeChannel()
	if !isSingleModeOpen {
		t.Error("expected isSingleModeOpen = true after OpenSingleModeChannel()")
	}
}

// ─── WaitTillSingleModeComplete ──────────────────────────────────────────────

func TestWaitTillSingleModeComplete_WhenNotOpen_ReturnsImmediately(t *testing.T) {
	resetCmdState()
	done := make(chan struct{})
	go func() { WaitTillSingleModeComplete(); close(done) }()
	select {
	case <-done:
	case <-time.After(300 * time.Millisecond):
		t.Fatal("WaitTillSingleModeComplete blocked when isSingleModeOpen=false")
	}
}

// ─── NotifySingleModeComplete ────────────────────────────────────────────────

func TestNotifySingleModeComplete_WhenNotOpen_IsNoOp(t *testing.T) {
	resetCmdState()
	NotifySingleModeComplete()
	if len(SingleModeChannel) != 0 {
		t.Error("NotifySingleModeComplete should not send when isSingleModeOpen=false")
	}
}

func TestNotifySingleModeComplete_WhenOpen_SendsMessage(t *testing.T) {
	resetCmdState()
	OpenSingleModeChannel()
	NotifySingleModeComplete() // SingleModeChannel is buffered(1) in TestMain — won't block
	// NotifySingleModeComplete sends but does NOT clear isSingleModeOpen —
	// that flag is only cleared by WaitTillSingleModeComplete after it receives.
	if len(SingleModeChannel) != 1 {
		t.Error("expected one message on SingleModeChannel after NotifySingleModeComplete")
	}
	<-SingleModeChannel // drain
}

// ── Reset freeze after hardware emergency: no completion/input send may block ──

func TestNotifyCmdComplete_DoubleNotifyNeverBlocks(t *testing.T) {
	// Drain anything left by other tests.
	select {
	case <-CommandExecStatusChannel:
	default:
	}
	OpenWaitChannel()
	done := make(chan struct{})
	go func() {
		// The stop handler and the motor driver both report completion
		// while nobody is reading any more (program already cancelled).
		cmdCompleteMu.Lock()
		isChannelOpen = true
		cmdCompleteMu.Unlock()
		NotifyCmdComplete()
		cmdCompleteMu.Lock()
		isChannelOpen = true // the old race: second sender still saw "open"
		cmdCompleteMu.Unlock()
		NotifyCmdComplete()
		close(done)
	}()
	select {
	case <-done:
	case <-time.After(time.Second):
		t.Fatal("NotifyCmdComplete blocked with a full completion buffer")
	}
}

func TestOpenWaitChannel_DropsStaleCompletion(t *testing.T) {
	select {
	case CommandExecStatusChannel <- CommandExecStatus{Completed: true}: // stale
	default:
	}
	OpenWaitChannel()
	select {
	case <-CommandExecStatusChannel:
		t.Fatal("stale completion would release the next command before it ran")
	default:
	}
	NotifyCmdComplete()
	WaitTillCmdComplete()
}

func TestWriteCommandExecInput_FullQueueDoesNotHangForever(t *testing.T) {
	orig := CommandExecInputChannel
	CommandExecInputChannel = make(chan CommandExecInput, 1)
	defer func() { CommandExecInputChannel = orig }()
	CommandExecInputChannel <- CommandExecInput{InputType: "x"} // nobody reads
	start := time.Now()
	WriteCommandExecInput("stop_prog_exec", "")
	if d := time.Since(start); d > cmdExecInputSendTimeout+time.Second {
		t.Fatalf("WriteCommandExecInput waited %v", d)
	}
}

func TestNotifySingleModeComplete_NoReaderDoesNotHangForever(t *testing.T) {
	isSingleModeOpen = true
	defer func() { isSingleModeOpen = false }()
	done := make(chan struct{})
	go func() { NotifySingleModeComplete(); close(done) }()
	select {
	case <-done:
	case <-time.After(4 * time.Second):
		t.Fatal("NotifySingleModeComplete blocked forever")
	}
}

func TestSendDriverAction_FullQueueReturnsFalseInsteadOfHanging(t *testing.T) {
	orig := DriverActionChannel
	DriverActionChannel = make(chan DriverAction, 1)
	defer func() { DriverActionChannel = orig }()
	DriverActionChannel <- DriverAction{Action: "X"} // listener stuck, queue full
	start := time.Now()
	if SendDriverAction(DriverAction{Action: "STOP_JOG"}) {
		t.Fatal("reported queued into a full queue")
	}
	if time.Since(start) > 3*time.Second {
		t.Fatal("waited too long")
	}
}

// Stop/Reset/Emergency while a single-block program waits for "next line"
// must release it (it used to stay blocked forever and hold the run lock).
func TestReleaseSingleModeWait_StopReleasesWaitingProgram(t *testing.T) {
	OpenSingleModeChannel()
	got := make(chan bool, 1)
	go func() { got <- WaitTillSingleModeComplete() }()
	time.Sleep(20 * time.Millisecond)
	ReleaseSingleModeWait()
	select {
	case completed := <-got:
		if completed {
			t.Fatal("a Stop release must report 'not completed' so the program stops")
		}
	case <-time.After(time.Second):
		t.Fatal("program still blocked after Stop")
	}
}

func TestReleaseSingleModeWait_BeforeWaitStillReleases(t *testing.T) {
	OpenSingleModeChannel()
	ReleaseSingleModeWait() // Stop arrives just before the program reaches the wait
	done := make(chan bool, 1)
	go func() { done <- WaitTillSingleModeComplete() }()
	select {
	case completed := <-done:
		if completed {
			t.Fatal("expected cancelled")
		}
	case <-time.After(time.Second):
		t.Fatal("early Stop was lost - program blocked")
	}
}

func TestNextLine_StillWorksNormally(t *testing.T) {
	OpenSingleModeChannel()
	done := make(chan bool, 1)
	go func() { done <- WaitTillSingleModeComplete() }()
	time.Sleep(10 * time.Millisecond)
	NotifySingleModeComplete()
	if !<-done {
		t.Fatal("next line must report completed")
	}
}

// The HMI step-jog button stays locked until step_mode_completed: the reply
// must survive a momentarily full UI queue.
func TestStepModeComplete_FullUIQueueStillDelivered(t *testing.T) {
	orig := BroadCastUIChannel
	BroadCastUIChannel = make(chan SocketMessage, 1)
	defer func() { BroadCastUIChannel = orig }()
	BroadCastUIChannel <- SocketMessage{Event: "io_status"} // queue full
	done := make(chan struct{})
	go func() { StepModeComplete(); close(done) }()
	time.Sleep(50 * time.Millisecond)
	<-BroadCastUIChannel // UI listener catches up
	select {
	case <-done:
	case <-time.After(3 * time.Second):
		t.Fatal("StepModeComplete did not return")
	}
	if m := <-BroadCastUIChannel; m.Event != "step_mode_completed" {
		t.Fatalf("got %q, want step_mode_completed", m.Event)
	}
}
