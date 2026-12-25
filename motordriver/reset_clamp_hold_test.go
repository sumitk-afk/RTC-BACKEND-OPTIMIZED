package motordriver

import (
	"sync"
	"testing"
	"time"

	channels "EtherCAT/channels"
)

func withResetClampEnabled(t *testing.T, enabled bool) {
	old := resetClampEnabled
	resetClampEnabled = func(string) bool { return enabled }
	t.Cleanup(func() { resetClampEnabled = old })
}

func TestHoldClampOnReset(t *testing.T) {
	withResetClampEnabled(t, true)
	d := &MasterDevice{Name: "A", PdoDigOutReady: true}

	d.desiredDigOutVal.Store(breakBit)
	if !holdClampOnReset(d) {
		t.Fatal("clamp commanded + cl_dl=1: must hold clamp")
	}
	d.desiredDigOutVal.Store(0)
	if holdClampOnReset(d) {
		t.Fatal("table declamped: nothing to hold")
	}
	d.desiredDigOutVal.Store(breakBit)
	resetClampEnabled = func(string) bool { return false }
	if holdClampOnReset(d) {
		t.Fatal("cl_dl=0: no clamp handling on reset")
	}
}

// The reported bug: Reset on a clamped, servo-off table turned the servo on.
func TestForceServoCycle_ClampedTableStaysServoOff(t *testing.T) {
	pdoActive.Store(true)
	t.Cleanup(func() { pdoActive.Store(false) })
	withResetClampEnabled(t, true)

	d := &MasterDevice{Name: "A", PdoRxReady: true, PdoDigOutReady: true}
	d.desiredDigOutVal.Store(breakBit | 0x00010000)
	d.pdoShutdownActive.Store(true)
	d.PDOStatus.Store(0x0221) // Ready To Switch On (clamped idle)

	start := time.Now()
	forceServoCycle([]*MasterDevice{d})

	if !d.pdoShutdownActive.Load() {
		t.Fatal("reset must keep a clamped table's servo OFF")
	}
	if d.pdoForcedServoCycleActive.Load() {
		t.Fatal("no servo cycle for a clamped table")
	}
	if d.desiredDigOutVal.Load()&breakBit == 0 {
		t.Fatal("clamp output must stay ON")
	}
	if time.Since(start) > 50*time.Millisecond {
		t.Fatal("held-clamped drive should be skipped immediately")
	}
}

func TestForceServoCycle_DeclampedTableStillEnabled(t *testing.T) {
	pdoActive.Store(true)
	t.Cleanup(func() { pdoActive.Store(false) })
	withResetClampEnabled(t, true)

	d := &MasterDevice{Name: "A", PdoRxReady: true, PdoDigOutReady: true}
	d.pdoShutdownActive.Store(true)
	d.PDOStatus.Store(0x0637) // already enabled
	forceServoCycle([]*MasterDevice{d})
	if d.pdoShutdownActive.Load() {
		t.Fatal("declamped table: reset behaves as before (shutdown cleared)")
	}
}

func TestHeldClampStateOK(t *testing.T) {
	ok := []uint16{0x0221, 0x0223, 0x0637}
	bad := []uint16{0x0240, 0x0208, 0x0617}
	for _, sw := range ok {
		if !heldClampStateOK(sw) {
			t.Errorf("0x%04X should be OK", sw)
		}
	}
	for _, sw := range bad {
		if heldClampStateOK(sw) {
			t.Errorf("0x%04X should not be OK", sw)
		}
	}
}

// Err 87 was not cleared by Reset on a held-clamped table: the Shutdown
// controlword overwrote the fault reset every cycle.
func TestHeldOffControlword_FaultResetWins(t *testing.T) {
	a6 := A6Minas{}
	if cw := heldOffControlword(0x06B8, true, a6); cw != a6.FaultResetControlword() {
		t.Fatalf("faulted + reset requested: want fault reset 0x%04X, got 0x%04X", a6.FaultResetControlword(), cw)
	}
	if cw := heldOffControlword(0x06B8, false, a6); cw != 0x0006 {
		t.Fatalf("faulted, no reset requested: want shutdown 0x0006, got 0x%04X", cw)
	}
	// Fault cleared (Switch On Disabled / Ready To Switch On): servo stays off.
	for _, sw := range []uint16{0x0240, 0x0221} {
		if cw := heldOffControlword(sw, true, a6); cw != 0x0006 {
			t.Fatalf("sw=0x%04X after fault reset: want shutdown 0x0006, got 0x%04X", sw, cw)
		}
	}
	// Quick Stop Active keeps its existing handling.
	if cw := heldOffControlword(0x0607, false, a6); cw != 0x0000 {
		t.Fatalf("quick stop active: want 0x0000, got 0x%04X", cw)
	}
}

// ---- Emergency / Reset priority (queue bypass, abortable waits) ----

func TestDrainActionQueue_DiscardsCommandsKeepsExit(t *testing.T) {
	prev := channels.DriverActionChannel
	ch := make(chan channels.DriverAction, 10)
	channels.DriverActionChannel = ch
	t.Cleanup(func() { channels.DriverActionChannel = prev })

	ch <- channels.DriverAction{Action: channels.MANUAL_JOG}
	ch <- channels.DriverAction{Action: channels.STOP_JOG}
	ch <- channels.DriverAction{Action: channels.MANUAL_JOG}
	if n := drainActionQueue(); n != 3 || len(ch) != 0 {
		t.Fatalf("expected 3 discarded and empty queue, got n=%d len=%d", n, len(ch))
	}

	ch <- channels.DriverAction{Action: channels.STOP_JOG}
	ch <- channels.DriverAction{Action: channels.EXIT_DRIVE_LISTENER}
	drainActionQueue()
	if len(ch) != 1 || (<-ch).Action != channels.EXIT_DRIVE_LISTENER {
		t.Fatal("listener exit message must not be dropped")
	}
}

func TestSequenceAbort_TokenPerSequence(t *testing.T) {
	d := &MasterDevice{Name: "SEQ"}
	beginSequence(d)
	if seqAborted(d) {
		t.Fatal("fresh sequence must not be aborted")
	}
	abortSequences("test")
	if !seqAborted(d) {
		t.Fatal("sequence must be aborted after emergency/reset")
	}
	beginSequence(d)
	if seqAborted(d) {
		t.Fatal("an old emergency/reset must not abort a new sequence")
	}
}

// The reported case: wire off, DCL never comes; Reset must not wait cldl_timing.
func TestReadDeclampSignal_AbortedByReset(t *testing.T) {
	a6 := A6Minas{}
	d := &MasterDevice{Name: "DCLABORT", PdoDIReady: true}
	beginSequence(d)
	go func() { time.Sleep(50 * time.Millisecond); abortSequences("test reset") }()
	start := time.Now()
	ok, err := a6.readDeclampSignal(d, 5000)
	if ok || err != errSequenceAborted {
		t.Fatalf("expected aborted, got ok=%v err=%v", ok, err)
	}
	if el := time.Since(start); el > 500*time.Millisecond {
		t.Fatalf("abort too slow: %v (cldl_timing must not be waited out)", el)
	}
}

func TestReadClampSignal_AbortedByEmergency(t *testing.T) {
	a6 := A6Minas{}
	d := &MasterDevice{Name: "CLABORT", PdoDIReady: true}
	beginSequence(d)
	go func() { time.Sleep(50 * time.Millisecond); abortSequences("test emergency") }()
	start := time.Now()
	ok, err := a6.readClampSignal(d, 5000)
	if ok || err != errSequenceAborted {
		t.Fatalf("expected aborted, got ok=%v err=%v", ok, err)
	}
	if time.Since(start) > 500*time.Millisecond {
		t.Fatal("abort too slow")
	}
}

func TestWaitForServoOn_AbortedByReset(t *testing.T) {
	prev := pdoActive.Load()
	pdoActive.Store(true)
	t.Cleanup(func() { pdoActive.Store(prev) })
	d := &MasterDevice{Name: "SONABORT"}
	d.PDOStatus.Store(0x0221) // never reaches Operation Enabled
	beginSequence(d)
	go func() { time.Sleep(30 * time.Millisecond); abortSequences("test reset") }()
	start := time.Now()
	if waitForServoOn(d, 5*time.Second) {
		t.Fatal("must report not-on when aborted")
	}
	if time.Since(start) > 500*time.Millisecond {
		t.Fatal("abort too slow")
	}
}

func TestClampDwell_ResetAbortsDeclampDelay_SkipsClampDelay(t *testing.T) {
	channels.ClearEmergency()
	d := &MasterDevice{Name: "DWELL"}

	beginSequence(d)
	go func() { time.Sleep(30 * time.Millisecond); abortSequences("test reset") }()
	start := time.Now()
	if clampDwell(d, "DECLAMP_DELAY", 3000, true) {
		t.Fatal("declamp delay must abort on reset (table must not move)")
	}
	if time.Since(start) > 500*time.Millisecond {
		t.Fatal("declamp delay abort too slow")
	}

	beginSequence(d)
	go func() { time.Sleep(30 * time.Millisecond); abortSequences("test emergency") }()
	start = time.Now()
	if !clampDwell(d, "CLAMP_DELAY", 3000, false) {
		t.Fatal("clamp delay must not fail: clamping is the safe direction")
	}
	if time.Since(start) > 500*time.Millisecond {
		t.Fatal("clamp delay must be skipped on emergency/reset")
	}
}

// ZERO REF: the HMI locks the button until gotozero_done; every request must
// end with it, including a press rejected because one is already running.
func TestZeroRef_BusyPressStillReleasesHMI(t *testing.T) {
	var got []string
	orig := zeroRefDone
	zeroRefDone = func(msg string) { got = append(got, msg) }
	defer func() { zeroRefDone = orig; zeroReferenceActive.Store(false) }()

	zeroReferenceActive.Store(true) // a zero ref (or its FIN pulse) is running
	startZeroReference(nil)
	if len(got) != 1 || got[0] != "zero reference already running" {
		t.Fatalf("busy press must still send gotozero_done, got %v", got)
	}
	if !zeroReferenceActive.Load() {
		t.Fatal("busy press must not clear the running zero ref's flag")
	}
}

func TestZeroRef_FailureReleasesHMIAndFlag(t *testing.T) {
	var got []string
	orig := zeroRefDone
	zeroRefDone = func(msg string) {
		if zeroReferenceActive.Load() {
			t.Error("flag must be cleared before gotozero_done is sent")
		}
		got = append(got, msg)
	}
	defer func() { zeroRefDone = orig; zeroReferenceActive.Store(false) }()

	dev := &MasterDevice{}
	dev.Name = "ZTEST"
	startZeroReference(dev) // PDO not active in tests -> moveToZero fails
	if len(got) != 1 || got[0] != "goto zero failed" {
		t.Fatalf("failed zero ref must send gotozero_done, got %v", got)
	}
	if zeroReferenceActive.Load() {
		t.Fatal("flag still set after failure")
	}
}

// ── Reset must always release the HMI (reset_done), even if a step hangs ──

func TestResetWatchdog_StuckResetReleasesHMI(t *testing.T) {
	fire := make(chan time.Time, 1)
	orig := resetWatchdogNow
	resetWatchdogNow = func(uint64) <-chan time.Time { return fire }
	origUI := channels.BroadCastUIChannel
	ui := make(chan channels.SocketMessage, 10) // the HMI
	channels.BroadCastUIChannel = ui
	defer func() {
		resetWatchdogNow = orig
		channels.BroadCastUIChannel = origUI
		systemResetInProgress.Store(false)
		resetStuck.Store(false)
	}()

	id := resetRunID.Add(1)
	systemResetInProgress.Store(true)
	setResetStage("stop and reset program executor")
	done := make(chan struct{})
	go func() { resetWatchdog(id); close(done) }()
	fire <- time.Now() // 20 s passed, reset still running
	<-done
	if !resetStuck.Load() {
		t.Fatal("watchdog did not flag the stuck reset")
	}
	if !uiGot(ui, "reset_done") {
		t.Fatal("watchdog did not send reset_done")
	}
	// A further Reset press while stuck must return at once (it answers
	// reset_done instead of being silently dropped).
	finished := make(chan struct{})
	go func() { performSysReset(false); close(finished) }()
	select {
	case <-finished:
	case <-time.After(time.Second):
		t.Fatal("Reset press while stuck did not return")
	}
	if !uiGot(ui, "reset_done") {
		t.Fatal("Reset press while stuck got no reset_done")
	}
}

func uiGot(ui chan channels.SocketMessage, event string) bool {
	for {
		select {
		case m := <-ui:
			if m.Event == event {
				return true
			}
		default:
			return false
		}
	}
}

func TestResetWatchdog_FinishedResetIsIgnored(t *testing.T) {
	fire := make(chan time.Time, 1)
	orig := resetWatchdogNow
	resetWatchdogNow = func(uint64) <-chan time.Time { return fire }
	defer func() { resetWatchdogNow = orig; resetStuck.Store(false) }()

	id := resetRunID.Add(1)
	systemResetInProgress.Store(false) // finished in time
	resetRunID.Add(1)
	fire <- time.Now()
	resetWatchdog(id)
	if resetStuck.Load() {
		t.Fatal("watchdog fired for a reset that had finished")
	}
}

// notifyDriverStatusWithWait (workoffset, FIN, move-to-degree) must not wait
// forever when Reset replaced the status listener in the meantime.
func TestNotifyDriverStatusWithWait_ListenerGoneDoesNotHang(t *testing.T) {
	origCh := channels.BroadCastDriveStatusChannel
	origReply := driveStatusUpdated
	channels.BroadCastDriveStatusChannel = make(chan channels.DriverStatus, 10) // nobody reads
	driveStatusUpdated = make(chan bool)                                        // nobody replies
	isStatusListening.Store(true)
	defer func() {
		channels.BroadCastDriveStatusChannel = origCh
		driveStatusUpdated = origReply
		isStatusListening.Store(false)
	}()
	dev := &MasterDevice{}
	dev.Name = "WTEST"
	done := make(chan struct{})
	go func() { notifyDriverStatusWithWait("fin_signal", "1", dev); close(done) }()
	select {
	case <-done:
	case <-time.After(statusReplyTimeout + 2*time.Second):
		t.Fatal("notifyDriverStatusWithWait hung")
	}
	if waitForDriveStatusUpdate.Load() {
		t.Fatal("wait flag left set")
	}
}

// ── External (Pi GPIO) FIN / ALM outputs ──

func TestExternalOutputs_DisabledDoesNothing(t *testing.T) {
	SetExternalOutputs(nil, nil)
	if setExternalFin(true) {
		t.Fatal("FIN reported as external while disabled")
	}
	dev := &MasterDevice{}
	dev.Name = "XA"
	if got := updateAlarmOutput(dev, true); got != true {
		t.Fatal("disabled: ALM lamp must stay the drive fault lamp (old behaviour)")
	}
}

func TestExternalAlarm_AnyDriveAlarmAndOnlyOnChange(t *testing.T) {
	var calls []bool
	SetExternalOutputs(nil, func(alarm bool) { calls = append(calls, alarm) })
	defer SetExternalOutputs(nil, nil)

	noteExternalAlarm("A", false) // first value always written
	noteExternalAlarm("A", false) // unchanged: no write
	noteExternalAlarm("B", true)  // B in alarm -> output alarm
	noteExternalAlarm("A", false) // still alarm because of B: no write
	noteExternalAlarm("B", false) // all healthy -> output healthy
	want := []bool{false, true, false}
	if len(calls) != len(want) {
		t.Fatalf("writes %v, want %v", calls, want)
	}
	for i := range want {
		if calls[i] != want[i] {
			t.Fatalf("writes %v, want %v", calls, want)
		}
	}
}

func TestExternalAlarm_WorksWithoutDriveAlarmMask(t *testing.T) {
	var last *bool
	SetExternalOutputs(nil, func(alarm bool) { v := alarm; last = &v })
	defer SetExternalOutputs(nil, nil)
	dev := &MasterDevice{}
	dev.Name = "XB"
	dev.PDOStatus.Store(0x0008) // drive fault bit
	if !updateAlarmOutput(dev, false) {
		t.Fatal("ALM lamp must show the alarm")
	}
	if last == nil || !*last {
		t.Fatal("external ALM not driven to alarm")
	}
}

func TestExternalFin_OnThenOffAroundPulse(t *testing.T) {
	var seq []bool
	SetExternalOutputs(func(on bool) { seq = append(seq, on) }, nil)
	defer SetExternalOutputs(nil, nil)
	if !setExternalFin(true) {
		t.Fatal("FIN hook not installed")
	}
	setExternalFin(false)
	if len(seq) != 2 || !seq[0] || seq[1] {
		t.Fatalf("FIN sequence %v, want [true false]", seq)
	}
}

// ── External (Pi GPIO) UNCLAMP: ON only when every condition holds ──

func unclampTestDev() *MasterDevice {
	d := &MasterDevice{}
	d.Name = "UC"
	d.pdoInputsValid.Store(true)
	d.PDOStatus.Store(0x0637) // operation enabled, no fault
	d.desiredDigOutVal.Store(0)
	return d
}

func TestUnclampWanted_AllConditions(t *testing.T) {
	pdoActive.Store(true)
	channels.ClearEmergency()
	defer pdoActive.Store(false)

	d := unclampTestDev()
	if ok, why := unclampWanted([]*MasterDevice{d}); !ok {
		t.Fatalf("servo on + declamp commanded must unclamp (%s)", why)
	}

	cases := []struct {
		name string
		set  func(*MasterDevice)
	}{
		{"clamp commanded", func(d *MasterDevice) { d.desiredDigOutVal.Store(breakBit) }},
		{"servo off (switched on)", func(d *MasterDevice) { d.PDOStatus.Store(0x0633) }},
		{"servo off (ready)", func(d *MasterDevice) { d.PDOStatus.Store(0x0631) }},
		{"drive fault", func(d *MasterDevice) { d.PDOStatus.Store(0x0638) }},
		{"drive data not current", func(d *MasterDevice) { d.pdoInputsValid.Store(false) }},
	}
	for _, c := range cases {
		d := unclampTestDev()
		c.set(d)
		if ok, _ := unclampWanted([]*MasterDevice{d}); ok {
			t.Errorf("%s: must clamp", c.name)
		}
	}

	channels.TriggerEmergency()
	if ok, _ := unclampWanted([]*MasterDevice{unclampTestDev()}); ok {
		t.Error("emergency latched: must clamp")
	}
	channels.ClearEmergency()

	pdoActive.Store(false)
	if ok, _ := unclampWanted([]*MasterDevice{unclampTestDev()}); ok {
		t.Error("EtherCAT not running: must clamp")
	}
	pdoActive.Store(true)
	if ok, _ := unclampWanted(nil); ok {
		t.Error("no drive: must clamp")
	}
}

func TestExternalUnclamp_LoopStartsClampedAndStops(t *testing.T) {
	pdoActive.Store(false) // no drive data: must start (and stay) clamped
	var mu sync.Mutex
	var seq []bool
	SetExternalUnclamp(func(on bool) { mu.Lock(); seq = append(seq, on); mu.Unlock() })
	time.Sleep(30 * time.Millisecond)
	SetExternalUnclamp(nil)
	mu.Lock()
	defer mu.Unlock()
	if len(seq) == 0 || seq[0] {
		t.Fatalf("UNCLAMP must start OFF (clamped), got %v", seq)
	}
	for _, v := range seq {
		if v {
			t.Fatalf("UNCLAMP switched on without drive data: %v", seq)
		}
	}
}
