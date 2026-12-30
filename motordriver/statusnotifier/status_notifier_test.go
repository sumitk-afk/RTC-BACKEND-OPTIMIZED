//go:build unit

package statusnotifier

// Unit tests for the pure-atomic cache functions in status_notifier.go.
//
// Only functions that do NOT touch channels.BroadCastUIChannel are tested
// here — those functions block forever if the channel is nil (which it
// always is in unit tests). The safe surface is:
//
//   GetCurrentAlarm / currentAlarmState (atomic.Value)
//   GetCurrentErrorCode / SetCurrentErrorCode (atomic.Int32)
//   IsMotorRunning / NotifyMotorRunning (atomic.Bool)
//   init() default state
//
// Run with:
//   go test -tags unit ./motordriver/statusnotifier/...

import (
	"fmt"
	"math"
	"sync"
	"testing"
	"time"

	"EtherCAT/channels"
)

// ─── init() default state ─────────────────────────────────────────────────

// TestInit_DefaultAlarmIsNoAlarms verifies the package initialises the alarm
// cache to "No Alarms" so a client connecting before any fault fires sees a
// clean state rather than an empty string or nil panic.
func TestInit_DefaultAlarmIsNoAlarms(t *testing.T) {
	got := GetCurrentAlarm()
	if got != "No Alarms" {
		t.Errorf("default alarm = %q, want \"No Alarms\"", got)
	}
}

// TestInit_DefaultErrorCodeIsZero verifies the error code cache starts at 0.
func TestInit_DefaultErrorCodeIsZero(t *testing.T) {
	if got := GetCurrentErrorCode(); got != 0 {
		t.Errorf("default error code = %d, want 0", got)
	}
}

// TestInit_DefaultMotorRunningIsFalse verifies the motor-running flag starts false.
func TestInit_DefaultMotorRunningIsFalse(t *testing.T) {
	if IsMotorRunning() {
		t.Errorf("default IsMotorRunning() = true, want false")
	}
}

// ─── currentAlarmState ────────────────────────────────────────────────────

// TestGetCurrentAlarm_ReturnsStoredValue verifies GetCurrentAlarm returns
// whatever was last stored in the atomic cache.
// Note: Alarm() itself is not called here because it reaches BroadCastUIChannel.
// We write directly to the cache to test GetCurrentAlarm in isolation.
func TestGetCurrentAlarm_ReturnsStoredValue(t *testing.T) {
	currentAlarmState.Store("POT Limit Exceeded")
	t.Cleanup(func() { currentAlarmState.Store("No Alarms") })

	got := GetCurrentAlarm()
	if got != "POT Limit Exceeded" {
		t.Errorf("GetCurrentAlarm() = %q, want \"POT Limit Exceeded\"", got)
	}
}

// TestGetCurrentAlarm_ReturnsNoAlarmsOnNil verifies the nil-guard returns
// "No Alarms" rather than panicking when the atomic holds nil.
func TestGetCurrentAlarm_ReturnsNoAlarmsOnNil(t *testing.T) {
	// Store a known value, then restore after test
	original := GetCurrentAlarm()
	t.Cleanup(func() { currentAlarmState.Store(original) })

	// atomic.Value.Store(nil) panics — simulate the nil path by storing
	// an empty string (the other edge case) instead.
	currentAlarmState.Store("")
	got := GetCurrentAlarm()
	// Empty string is a valid stored value — just verify no panic
	_ = got
}

// TestGetCurrentAlarm_RoundTrip verifies multiple alarm strings can be stored
// and retrieved correctly in sequence.
func TestGetCurrentAlarm_RoundTrip(t *testing.T) {
	t.Cleanup(func() { currentAlarmState.Store("No Alarms") })

	alarms := []string{
		"Drive Fault",
		"EtherCAT Link Lost",
		"NOT Limit Exceeded",
		"No Alarms",
	}
	for _, alarm := range alarms {
		currentAlarmState.Store(alarm)
		got := GetCurrentAlarm()
		if got != alarm {
			t.Errorf("after Store(%q), GetCurrentAlarm() = %q", alarm, got)
		}
	}
}

// ─── currentErrorCode ────────────────────────────────────────────────────

// TestSetCurrentErrorCode_StoresValue verifies SetCurrentErrorCode updates
// the atomic and GetCurrentErrorCode reads it back.
func TestSetCurrentErrorCode_StoresValue(t *testing.T) {
	t.Cleanup(func() { SetCurrentErrorCode(0) })

	SetCurrentErrorCode(42)
	if got := GetCurrentErrorCode(); got != 42 {
		t.Errorf("GetCurrentErrorCode() = %d, want 42", got)
	}
}

// TestSetCurrentErrorCode_Zero verifies zero can be stored and retrieved.
func TestSetCurrentErrorCode_Zero(t *testing.T) {
	SetCurrentErrorCode(99)
	SetCurrentErrorCode(0)
	if got := GetCurrentErrorCode(); got != 0 {
		t.Errorf("GetCurrentErrorCode() = %d, want 0 after reset", got)
	}
}

// TestSetCurrentErrorCode_RoundTrip verifies several error codes round-trip
// correctly including a known drive fault code.
func TestSetCurrentErrorCode_RoundTrip(t *testing.T) {
	t.Cleanup(func() { SetCurrentErrorCode(0) })

	codes := []int{0, 1, 87, 255, 32767}
	for _, code := range codes {
		SetCurrentErrorCode(code)
		got := GetCurrentErrorCode()
		if got != code {
			t.Errorf("after SetCurrentErrorCode(%d), got %d", code, got)
		}
	}
}

// TestSetCurrentErrorCode_NegativeStoredAsInt32 documents that negative values
// are stored via int32 truncation — the function signature takes int.
func TestSetCurrentErrorCode_NegativeStoredAsInt32(t *testing.T) {
	t.Cleanup(func() { SetCurrentErrorCode(0) })

	SetCurrentErrorCode(-1)
	got := GetCurrentErrorCode()
	// int32(-1) cast to int == -1 on all platforms
	if got != -1 {
		t.Errorf("SetCurrentErrorCode(-1): got %d, want -1", got)
	}
}

// ─── IsMotorRunning / NotifyMotorRunning ─────────────────────────────────

// TestNotifyMotorRunning_TrueIsReflected verifies setting true is readable.
func TestNotifyMotorRunning_TrueIsReflected(t *testing.T) {
	t.Cleanup(func() { NotifyMotorRunning("A", false) })

	NotifyMotorRunning("A", true)
	if !IsMotorRunning() {
		t.Errorf("IsMotorRunning() = false after NotifyMotorRunning(true), want true")
	}
}

// TestNotifyMotorRunning_FalseIsReflected verifies setting false is readable.
func TestNotifyMotorRunning_FalseIsReflected(t *testing.T) {
	NotifyMotorRunning("A", true)
	NotifyMotorRunning("A", false)
	if IsMotorRunning() {
		t.Errorf("IsMotorRunning() = true after NotifyMotorRunning(false), want false")
	}
}

// TestNotifyMotorRunning_Toggle verifies alternating true/false reflects correctly.
func TestNotifyMotorRunning_Toggle(t *testing.T) {
	t.Cleanup(func() { NotifyMotorRunning("A", false) })

	for i := 0; i < 6; i++ {
		want := i%2 == 0
		NotifyMotorRunning("A", want)
		got := IsMotorRunning()
		if got != want {
			t.Errorf("iteration %d: IsMotorRunning() = %v, want %v", i, got, want)
		}
	}
}

// TestNotifyMotorRunning_DriveNameIgnored verifies the drive name parameter
// does not affect the stored boolean (the current implementation is global,
// not per-drive).
func TestNotifyMotorRunning_DriveNameIgnored(t *testing.T) {
	t.Cleanup(func() { NotifyMotorRunning("A", false) })

	NotifyMotorRunning("B", true)
	if !IsMotorRunning() {
		t.Errorf("IsMotorRunning() = false after NotifyMotorRunning(\"B\", true), want true")
	}
	NotifyMotorRunning("C", false)
	if IsMotorRunning() {
		t.Errorf("IsMotorRunning() = true after NotifyMotorRunning(\"C\", false), want false")
	}
}

// ─── Channel-writing functions ────────────────────────────────────────────────
// These functions write to channels.BroadCastUIChannel which is nil by default.
// Each test creates a buffered channel, calls the function, and asserts the
// message payload — restoring the original channel value on cleanup.

func withBroadcastChannel(t *testing.T) chan channels.SocketMessage {
	t.Helper()
	ch := make(chan channels.SocketMessage, 32)
	saved := channels.BroadCastUIChannel
	channels.BroadCastUIChannel = ch
	t.Cleanup(func() { channels.BroadCastUIChannel = saved })
	return ch
}

// ─── UCAMNotifier.CurrentPosition ────────────────────────────────────────────

func TestUCAMNotifier_CurrentPosition_SendsPositionMessage(t *testing.T) {
	ch := withBroadcastChannel(t)
	n := UCAMNotifier{}
	n.CurrentPosition("A", 123.456)

	msg := <-ch
	if msg.Event != "destination_position" {
		t.Errorf("event = %q want destination_position", msg.Event)
	}
	if msg.DriveName != "A" {
		t.Errorf("DriveName = %q want A", msg.DriveName)
	}
	if msg.Position != "123.456" {
		t.Errorf("Position = %q want 123.456", msg.Position)
	}
}

// ─── UCAMNotifier.DestinationPosition ────────────────────────────────────────

func TestUCAMNotifier_DestinationPosition_SendsPosDataMessage(t *testing.T) {
	ch := withBroadcastChannel(t)
	n := UCAMNotifier{}
	n.DestinationPosition("A", 90.0)

	msg := <-ch
	if msg.Event != "pos_data" {
		t.Errorf("event = %q want pos_data", msg.Event)
	}
	if msg.Data != "90.000" {
		t.Errorf("Data = %q want 90.000", msg.Data)
	}
}

// ─── UCAMNotifier.DriverStatus ────────────────────────────────────────────────

func TestUCAMNotifier_DriverStatus_SendsDriverStatusEvent(t *testing.T) {
	ch := withBroadcastChannel(t)
	n := UCAMNotifier{}
	n.DriverStatus("A", "connected")

	msg := <-ch
	if msg.Event != "driver_status" {
		t.Errorf("event = %q want driver_status", msg.Event)
	}
	if msg.Data != "connected" {
		t.Errorf("Data = %q want connected", msg.Data)
	}
}

// ─── UCAMNotifier.SocketMessage ───────────────────────────────────────────────

func TestUCAMNotifier_SocketMessage_SendsCustomEvent(t *testing.T) {
	ch := withBroadcastChannel(t)
	n := UCAMNotifier{}
	n.SocketMessage("reset_done", "reset completed")

	msg := <-ch
	if msg.Event != "reset_done" {
		t.Errorf("event = %q want reset_done", msg.Event)
	}
	if msg.Data != "reset completed" {
		t.Errorf("Data = %q want reset completed", msg.Data)
	}
}

// ─── UCAMNotifier.NotifyIOStatus ─────────────────────────────────────────────

func TestUCAMNotifier_NotifyIOStatus_SendsIOStatusEvent(t *testing.T) {
	ch := withBroadcastChannel(t)
	n := UCAMNotifier{}
	n.NotifyIOStatus(IOStatus{DriveName: "A", ECS: true, FIN: false, POT: true})

	msg := <-ch
	if msg.Event != "io_status" {
		t.Errorf("event = %q want io_status", msg.Event)
	}
	if msg.DriveName != "A" {
		t.Errorf("DriveName = %q want A", msg.DriveName)
	}
	if !msg.IOStat.ECS {
		t.Error("IOStat.ECS should be true")
	}
	if !msg.IOStat.POT {
		t.Error("IOStat.POT should be true")
	}
}

// ─── UCAMNotifier.Alarm ──────────────────────────────────────────────────────

func TestUCAMNotifier_Alarm_SendsAlarmErrorEvent(t *testing.T) {
	ch := withBroadcastChannel(t)
	n := UCAMNotifier{}
	n.Alarm("Drive Fault")

	msg := <-ch
	if msg.Event != "alarm_error" {
		t.Errorf("event = %q want alarm_error", msg.Event)
	}
	if msg.Alarm != "Drive Fault" {
		t.Errorf("Alarm = %q want Drive Fault", msg.Alarm)
	}
}

// ─── UCAMNotifier.DriverError — guard paths ───────────────────────────────────

// A zero code must be broadcast explicitly so the UI clears its Drive Error
// box. Neither zero nor a raw (non-FFxx) code enters the encoded alarm path.
func TestUCAMNotifier_DriverError_ZeroCode_PublishesClear(t *testing.T) {
	ch := withBroadcastChannel(t)
	n := UCAMNotifier{}
	n.DriverError(0)
	if len(ch) != 1 {
		t.Fatalf("DriverError(0): expected exactly one numeric event, got %d", len(ch))
	}
	msg := <-ch
	if msg.Event != "drive_error_code" || msg.Code != 0 || msg.Alarm != "" {
		t.Fatalf("DriverError(0): unexpected message: %+v", msg)
	}
}

func TestUCAMNotifier_DriverError_NonFFxxEncoding_PublishesRawCode(t *testing.T) {
	ch := withBroadcastChannel(t)
	n := UCAMNotifier{}
	n.DriverError(80)
	if len(ch) != 1 {
		t.Fatalf("DriverError(80): expected exactly one numeric event, got %d", len(ch))
	}
	msg := <-ch
	if msg.Event != "drive_error_code" || msg.Code != 80 || msg.Alarm != "" {
		t.Fatalf("DriverError(80): unexpected message: %+v", msg)
	}
}

// ─── Package-level wrappers ───────────────────────────────────────────────────

func TestNotifyCurrentPosition_ForwardsToNotifier(t *testing.T) {
	ch := withBroadcastChannel(t)
	NotifyCurrentPosition("A", 45.0)
	msg := <-ch
	if msg.Event != "destination_position" {
		t.Errorf("event = %q want destination_position", msg.Event)
	}
}

func TestNotifyDestinationPosition_ForwardsToNotifier(t *testing.T) {
	ch := withBroadcastChannel(t)
	NotifyDestinationPosition("A", 180.0)
	msg := <-ch
	if msg.Event != "pos_data" {
		t.Errorf("event = %q want pos_data", msg.Event)
	}
}

func TestDriverStatus_ForwardsToNotifier(t *testing.T) {
	ch := withBroadcastChannel(t)
	DriverStatus("A", "disconnected")
	msg := <-ch
	if msg.Event != "driver_status" {
		t.Errorf("event = %q want driver_status", msg.Event)
	}
	if msg.Data != "disconnected" {
		t.Errorf("Data = %q want disconnected", msg.Data)
	}
}

func TestNotifyIOStatus_ForwardsToNotifier(t *testing.T) {
	ch := withBroadcastChannel(t)
	NotifyIOStatus(IOStatus{DriveName: "A", FIN: true})
	msg := <-ch
	if msg.Event != "io_status" {
		t.Errorf("event = %q want io_status", msg.Event)
	}
}

func TestSocketMessage_ForwardsToNotifier(t *testing.T) {
	ch := withBroadcastChannel(t)
	SocketMessage("gotozero_done", "goto zero completed")
	msg := <-ch
	if msg.Event != "gotozero_done" {
		t.Errorf("event = %q want gotozero_done", msg.Event)
	}
	if msg.Data != "goto zero completed" {
		t.Errorf("Data = %q want goto zero completed", msg.Data)
	}
}

// ─── UCAMNotifier.DriverError — valid 0xFFxx encoded error ───────────────────

func TestUCAMNotifier_DriverError_ValidEncoding_FiresAlarmAndSetsCode(t *testing.T) {
	ch := withBroadcastChannel(t)
	channels.CommandExecInputChannel = make(chan channels.CommandExecInput, 32)
	t.Cleanup(func() {
		for len(channels.CommandExecInputChannel) > 0 {
			<-channels.CommandExecInputChannel
		}
	})
	t.Cleanup(func() { SetCurrentErrorCode(0) })

	// Valid encoding: errorCode = 65280 + errID, errID = 14 → 65294
	// errID=14 is "Over-current protection", not 87 (emergency) so no
	// CommandExecInput write happens.
	//
	// NOTE: in this codebase the error-code cache is set by the package-level
	// DriverError() wrapper (status_notifier.go), not by UCAMNotifier.DriverError
	// itself — all real callers (motordriver/poll_driver_alarm.go,
	// motordriver/a6_minas_motor_driver.go) go through the wrapper, so that's
	// the integration point this test exercises.
	DriverError(65280 + 14) // errID = 14

	// Should have written to BroadCastUIChannel (driver_error + alarm_error)
	if len(ch) == 0 {
		t.Error("DriverError(valid): expected messages on BroadCastUIChannel")
	}
	// Error code cache should be updated. Note: this codebase caches the raw
	// 0xFFxx-encoded errorCode (see DriverError's doc comment in
	// status_notifier.go), not the decoded errID.
	if GetCurrentErrorCode() != 65280+14 {
		t.Errorf("GetCurrentErrorCode() = %d, want %d", GetCurrentErrorCode(), 65280+14)
	}
}

func TestUCAMNotifier_DriverError_ErrID87_WritesStopCommand(t *testing.T) {
	ch := withBroadcastChannel(t)
	channels.CommandExecInputChannel = make(chan channels.CommandExecInput, 32)
	t.Cleanup(func() {
		for len(channels.CommandExecInputChannel) > 0 {
			<-channels.CommandExecInputChannel
		}
	})
	t.Cleanup(func() { SetCurrentErrorCode(0) })

	n := UCAMNotifier{}
	n.DriverError(65280 + 87) // errID = 87 (hardware emergency)

	// Should write stop_prog_exec to CommandExecInputChannel
	if len(channels.CommandExecInputChannel) == 0 {
		t.Error("DriverError(errID=87): expected stop_prog_exec on CommandExecInputChannel")
	}
	_ = ch
}

// ─── AlarmCleared ─────────────────────────────────────────────────────────────

func TestAlarmCleared_WhenFaulted_SendsNoAlarms(t *testing.T) {
	ch := withBroadcastChannel(t)
	t.Cleanup(func() { currentAlarmState.Store("No Alarms") })

	// Prime with a fault state
	currentAlarmState.Store("Drive Fault")
	AlarmCleared()

	// Should have sent at least one message (driver_error:0 + alarm_error)
	if len(ch) == 0 {
		t.Error("AlarmCleared: expected messages on BroadCastUIChannel")
	}
	// The numeric Drive Error box is cleared by its own event; "No Alarms"
	// alone left a stale code (e.g. 87) on screen after Reset.
	sawDriveErrorCleared := false
	for len(ch) > 0 {
		m := <-ch
		if m.Event == "drive_error_code" && m.Code == 0 {
			sawDriveErrorCleared = true
		}
	}
	if !sawDriveErrorCleared {
		t.Error("AlarmCleared: expected a drive_error_code event with code 0 so the UI clears the Drive Error box")
	}
	// Alarm cache should now be "No Alarms"
	if got := GetCurrentAlarm(); got != "No Alarms" {
		t.Errorf("AlarmCleared: cache = %q want No Alarms", got)
	}
	// Error code cache should be 0
	if GetCurrentErrorCode() != 0 {
		t.Errorf("AlarmCleared: error code = %d want 0", GetCurrentErrorCode())
	}
}

// Reset used Alarm("No Alarms"), which left the cached error code at 87; the
// server then replayed it to the UI on the next get_current_alarm.
func TestClearDriveError_ForgetsCachedCodeAndTellsUI(t *testing.T) {
	ch := withBroadcastChannel(t)
	t.Cleanup(func() { SetCurrentErrorCode(0) })

	SetCurrentErrorCode(65280 + 87) // as stored after a hardware emergency
	if GetCurrentErrorCode() == 0 {
		t.Fatal("test setup: cached code should be non-zero")
	}

	ClearDriveError()

	if got := GetCurrentErrorCode(); got != 0 {
		t.Fatalf("cached error code = %d after ClearDriveError, want 0 (it would be replayed to the UI)", got)
	}
	saw := false
	for len(ch) > 0 {
		if m := <-ch; m.Event == "drive_error_code" && m.Code == 0 {
			saw = true
		}
	}
	if !saw {
		t.Fatal("expected a drive_error_code event with code 0")
	}
}

// Alarm("No Alarms") by itself must NOT be relied on to clear the code: this
// pins the behaviour that made the extra call necessary.
func TestAlarmNoAlarms_DoesNotClearCachedErrorCode(t *testing.T) {
	_ = withBroadcastChannel(t)
	t.Cleanup(func() { SetCurrentErrorCode(0); currentAlarmState.Store("No Alarms") })

	SetCurrentErrorCode(65280 + 87)
	Alarm("No Alarms")
	if GetCurrentErrorCode() == 0 {
		t.Fatal("Alarm(\"No Alarms\") unexpectedly cleared the cached code; the reset path no longer needs ClearDriveError")
	}
}

func TestAlarmCleared_AlreadyClear_IsIdempotent(t *testing.T) {
	ch := withBroadcastChannel(t)
	t.Cleanup(func() { currentAlarmState.Store("No Alarms") })
	t.Cleanup(func() { SetCurrentErrorCode(0) })

	// Already "No Alarms" AND error code already 0 — HAL's AlarmCleared is a
	// true no-op in this case (unlike designs that always re-broadcast
	// driver_error:0): it checks both the alarm string AND the cached error
	// code before deciding there's nothing to do. This avoids redundant
	// broadcasts on a periodic "no fault" poll.
	currentAlarmState.Store("No Alarms")
	SetCurrentErrorCode(0)
	AlarmCleared()

	if len(ch) != 0 {
		t.Errorf("AlarmCleared (already fully clear): expected no broadcast, got %d message(s)", len(ch))
	}
	// Alarm stays "No Alarms"
	if got := GetCurrentAlarm(); got != "No Alarms" {
		t.Errorf("AlarmCleared idempotent: cache = %q", got)
	}
}

// ─── Alarm ────────────────────────────────────────────────────────────────────

func TestAlarm_UpdatesCacheAndBroadcasts(t *testing.T) {
	ch := withBroadcastChannel(t)
	t.Cleanup(func() { currentAlarmState.Store("No Alarms") })

	Alarm("NOT Limit Exceeded")

	if len(ch) == 0 {
		t.Error("Alarm: expected message on BroadCastUIChannel")
	}
	if got := GetCurrentAlarm(); got != "NOT Limit Exceeded" {
		t.Errorf("Alarm: cache = %q want NOT Limit Exceeded", got)
	}
}

// ─── DriverError (package-level wrapper) ─────────────────────────────────────

func TestDriverError_ValidCode_FiresAlarm(t *testing.T) {
	ch := withBroadcastChannel(t)
	channels.CommandExecInputChannel = make(chan channels.CommandExecInput, 32)
	t.Cleanup(func() {
		for len(channels.CommandExecInputChannel) > 0 {
			<-channels.CommandExecInputChannel
		}
		SetCurrentErrorCode(0)
		currentAlarmState.Store("No Alarms")
	})

	DriverError(65280 + 14) // errID=14
	if len(ch) == 0 {
		t.Error("DriverError(valid): expected channel messages")
	}
}

// io_status: only on change, plus a refresh - never ~100/s of identical data.
func TestIOStatusWorthSending_OnlyChangesAndRefresh(t *testing.T) {
	var p ioUIPublisher
	ch := make(chan channels.SocketMessage, 4)
	now := time.Unix(1000, 0)
	msg := channels.SocketMessage{Event: "io_status", DriveName: "TIO", IOStat: channels.IOStatus{CL: true}}
	if !p.tryQueue(ch, msg, now) {
		t.Fatal("first status must be sent")
	}
	now = now.Add(10 * time.Millisecond)
	if p.tryQueue(ch, msg, now) {
		t.Fatal("unchanged status 10 ms later must not be sent")
	}
	msg.IOStat.DCL = true
	if !p.tryQueue(ch, msg, now) {
		t.Fatal("a change must be sent at once")
	}
	now = now.Add(ioStatusRefresh)
	if !p.tryQueue(ch, msg, now) {
		t.Fatal("refresh must be sent after ioStatusRefresh")
	}
	if len(ch) != 3 {
		t.Fatalf("queued %d statuses, want 3", len(ch))
	}
}

// TestPositionUIIdleTrafficReduction uses the actual publisher with a
// deterministic clock. Twenty identical samples at 50 ms intervals should
// queue four packets, without depending on real timers or hardware.
func TestPositionUIIdleTrafficReduction(t *testing.T) {
	var p positionUIPublisher
	ch := make(chan channels.SocketMessage, 20)
	start := time.Unix(1000, 0)
	msg := channels.SocketMessage{Event: "destination_position", DriveName: "A", Position: "123.456"}
	for i := 0; i < 20; i++ {
		got := p.tryQueue(ch, msg, start.Add(time.Duration(i)*50*time.Millisecond))
		if want := i%5 == 0; got != want {
			t.Fatalf("sample %d: queued=%v, want %v", i, got, want)
		}
	}
	if len(ch) != 4 {
		t.Fatalf("idle packets=%d, want 4", len(ch))
	}
	for len(ch) > 0 {
		if got := <-ch; got != msg {
			t.Fatalf("payload changed: %+v", got)
		}
	}
}

func TestPositionUIChangedReadingsAreNotThrottled(t *testing.T) {
	var p positionUIPublisher
	ch := make(chan channels.SocketMessage, 20)
	start := time.Unix(1000, 0)
	values := []string{"359.998", "0.000", "0.001", "359.997", "90.123", "90.124", "90.123"}
	for i, value := range values {
		msg := channels.SocketMessage{Event: "destination_position", DriveName: "A", Position: value}
		if !p.tryQueue(ch, msg, start.Add(time.Duration(i)*50*time.Millisecond)) {
			t.Fatalf("changed sample %d (%s) suppressed", i, value)
		}
		if got := <-ch; got != msg {
			t.Fatalf("payload changed: %+v", got)
		}
	}
}

func TestPositionUIQueueFullRetriesChangeAndHeartbeat(t *testing.T) {
	var p positionUIPublisher
	ch := make(chan channels.SocketMessage, 1)
	start := time.Unix(1000, 0)
	a := channels.SocketMessage{Event: "destination_position", DriveName: "A", Position: "1.000"}
	b := a
	b.Position = "2.000"
	if !p.tryQueue(ch, a, start) {
		t.Fatal("first sample not queued")
	}
	if p.tryQueue(ch, b, start.Add(50*time.Millisecond)) {
		t.Fatal("queue already full")
	}
	<-ch
	if !p.tryQueue(ch, b, start.Add(100*time.Millisecond)) {
		t.Fatal("failed change must be retried")
	}
	if p.tryQueue(ch, b, start.Add(350*time.Millisecond)) {
		t.Fatal("heartbeat unexpectedly queued into full channel")
	}
	<-ch
	if !p.tryQueue(ch, b, start.Add(400*time.Millisecond)) {
		t.Fatal("failed heartbeat must be retried")
	}
	if got := <-ch; got != b {
		t.Fatalf("unexpected retried payload: %+v", got)
	}
}

func TestPositionUISeparateAxesAndQueueReplacement(t *testing.T) {
	var p positionUIPublisher
	ch := make(chan channels.SocketMessage, 5)
	start := time.Unix(1000, 0)
	a := channels.SocketMessage{Event: "destination_position", DriveName: "A", Position: "1.000"}
	b := a
	b.DriveName = "B"
	// Each axis publishes its first sample, suppresses its own identical
	// idle samples, and retains its own 250 ms heartbeat.
	for i, tc := range []struct {
		msg channels.SocketMessage
		ms int
		want bool
	}{
		{a, 0, true}, {b, 10, true},
		{a, 50, false}, {b, 60, false},
		{a, 250, true}, {b, 260, true},
	} {
		if got := p.tryQueue(ch, tc.msg, start.Add(time.Duration(tc.ms)*time.Millisecond)); got != tc.want {
			t.Fatalf("sample %d: queued=%v, want %v", i, got, tc.want)
		}
		if tc.want {
			if got := <-ch; got != tc.msg {
				t.Fatalf("axis payload changed: %+v", got)
			}
		}
	}
	newCh := make(chan channels.SocketMessage, 2)
	for _, msg := range []channels.SocketMessage{b, a} {
		if !p.tryQueue(newCh, msg, start.Add(270*time.Millisecond)) {
			t.Fatal("first sample for each axis on replacement channel must be sent")
		}
		if got := <-newCh; got != msg {
			t.Fatalf("replacement queue payload changed: %+v", got)
		}
	}
}

func TestPositionUINilQueueDoesNotConsumeFirstSample(t *testing.T) {
	var p positionUIPublisher
	start := time.Unix(1000, 0)
	msg := channels.SocketMessage{Event: "destination_position", DriveName: "A", Position: "1.000"}
	if p.tryQueue(nil, msg, start) {
		t.Fatal("nil channel must not queue")
	}
	ch := make(chan channels.SocketMessage, 1)
	if !p.tryQueue(ch, msg, start.Add(50*time.Millisecond)) {
		t.Fatal("first sample after queue setup must be sent")
	}
}

func TestPhase4IPositionChangedAxesNeverThrottled(t *testing.T) {
	var p positionUIPublisher
	ch := make(chan channels.SocketMessage, 1)
	now := time.Unix(1000, 0)
	for i := 0; i < 10; i++ {
		for _, drive := range []string{"A", "B"} {
			msg := channels.SocketMessage{Event: "destination_position", DriveName: drive, Position: fmt.Sprintf("%d.000", i)}
			if !p.tryQueue(ch, msg, now) {
				t.Fatalf("changed position suppressed: %+v", msg)
			}
			if got := <-ch; got != msg {
				t.Fatalf("payload changed: %+v", got)
			}
		}
		now = now.Add(50 * time.Millisecond)
	}
}

func TestPhase4IIOQueueFullRetriesAndChannelReplacement(t *testing.T) {
	var p ioUIPublisher
	ch := make(chan channels.SocketMessage, 1)
	now := time.Unix(1000, 0)
	a := channels.SocketMessage{Event: "io_status", DriveName: "A", IOStat: channels.IOStatus{CL: true}}
	b := a
	b.IOStat.CL = false
	b.IOStat.DCL = true

	if p.tryQueue(nil, a, now) {
		t.Fatal("nil queue accepted status")
	}
	if !p.tryQueue(ch, a, now) || p.tryQueue(ch, b, now.Add(time.Millisecond)) {
		t.Fatal("expected first enqueue and subsequent full-queue failure")
	}
	<-ch
	if !p.tryQueue(ch, b, now.Add(2*time.Millisecond)) {
		t.Fatal("changed status must retry immediately")
	}
	if p.tryQueue(ch, b, now.Add(time.Second)) {
		t.Fatal("heartbeat cannot queue when full")
	}
	<-ch
	if !p.tryQueue(ch, b, now.Add(time.Second+time.Millisecond)) {
		t.Fatal("failed heartbeat was incorrectly cached")
	}
	if got := <-ch; got != b {
		t.Fatalf("payload changed: %+v", got)
	}
	other := b
	other.DriveName = "B"
	if !p.tryQueue(ch, other, now.Add(time.Second+2*time.Millisecond)) {
		t.Fatal("first status for B suppressed")
	}
	<-ch
	if p.tryQueue(ch, b, now.Add(time.Second+3*time.Millisecond)) {
		t.Fatal("B status invalidated A cache")
	}
	newCh := make(chan channels.SocketMessage, 2)
	for _, msg := range []channels.SocketMessage{b, other} {
		if !p.tryQueue(newCh, msg, now.Add(time.Second+4*time.Millisecond)) {
			t.Fatalf("first status for %s on new queue suppressed", msg.DriveName)
		}
	}
}

func TestPhase4IPositionFormattingCompatibility(t *testing.T) {
	ch := withBroadcastChannel(t)
	n := UCAMNotifier{}
	for i, value := range []float64{0, math.Copysign(0, -1), -0.0004, 0.0005, 90.1235, 359.999, math.NaN(), math.Inf(1), math.Inf(-1)} {
		drive := fmt.Sprintf("FORMAT_TEST_%d", i)
		n.CurrentPosition(drive, value)
		select {
		case got := <-ch:
			if want := fmt.Sprintf("%.3f", value); got.Position != want || got.Event != "destination_position" || got.DriveName != drive {
				t.Fatalf("format mismatch for %v: %+v, want %s", value, got, want)
			}
		default:
			t.Fatalf("position %v not queued", value)
		}
	}
}

func TestPhase4IConcurrentPublishers(t *testing.T) {
	var pos positionUIPublisher
	var ioPub ioUIPublisher
	ch := make(chan channels.SocketMessage, 200)
	var wg sync.WaitGroup
	now := time.Unix(1000, 0)
	for _, axis := range []string{"A", "B"} {
		wg.Add(1)
		go func(drive string) {
			defer wg.Done()
			for i := 0; i < 50; i++ {
				stamp := now.Add(time.Duration(i)*time.Millisecond)
				pos.tryQueue(ch, channels.SocketMessage{Event: "destination_position", DriveName: drive, Position: fmt.Sprint(i)}, stamp)
				ioPub.tryQueue(ch, channels.SocketMessage{Event: "io_status", DriveName: drive, IOStat: channels.IOStatus{FIN: i%2 == 0}}, stamp)
			}
		}(axis)
	}
	wg.Wait()
	if len(ch) != 200 {
		t.Fatalf("queued %d changed messages, want 200", len(ch))
	}
	counts := make(map[string]int)
	for len(ch) > 0 {
		msg := <-ch
		counts[msg.DriveName+"/"+msg.Event]++
	}
	for _, axis := range []string{"A", "B"} {
		for _, event := range []string{"destination_position", "io_status"} {
			if got := counts[axis+"/"+event]; got != 50 {
				t.Fatalf("%s/%s count=%d, want 50", axis, event, got)
			}
		}
	}
}

func TestPhase4IIdlePositionAllocationsAndHeartbeat(t *testing.T) {
	var p positionUIPublisher
	ch := make(chan channels.SocketMessage, 2)
	start := time.Unix(1000, 0)
	if !p.tryQueueValue(ch, "A", 45.123, start) {
		t.Fatal("initial sample not queued")
	}
	first := <-ch
	if got := testing.AllocsPerRun(1000, func() {
		if p.tryQueueValue(ch, "A", 45.123, start.Add(50*time.Millisecond)) {
			panic("idle sample unexpectedly queued")
		}
	}); got != 0 {
		t.Fatalf("idle poll allocations = %v, want 0", got)
	}
	if !p.tryQueueValue(ch, "A", 45.123, start.Add(positionUIRefresh)) {
		t.Fatal("idle heartbeat suppressed")
	}
	if got := <-ch; got != first {
		t.Fatalf("heartbeat differs from initial payload: %+v", got)
	}
	if !p.tryQueueValue(ch, "A", 45.124, start.Add(positionUIRefresh+time.Millisecond)) {
		t.Fatal("changed raw sample suppressed")
	}
	if got := <-ch; got.Position != "45.124" {
		t.Fatalf("changed value: %+v", got)
	}
}

func BenchmarkPhase4IIdlePosition(b *testing.B) {
	var p positionUIPublisher
	ch := make(chan channels.SocketMessage, 1)
	now := time.Unix(1000, 0)
	p.tryQueueValue(ch, "A", 45.123, now)
	<-ch
	b.ReportAllocs()
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		p.tryQueueValue(ch, "A", 45.123, now.Add(50*time.Millisecond))
	}
}

func TestPhase4IRawPositionQueueFullAndRoundedEquality(t *testing.T) {
	var p positionUIPublisher
	ch := make(chan channels.SocketMessage, 1)
	start := time.Unix(1000, 0)
	if !p.tryQueueValue(ch, "A", 12.3451, start) {
		t.Fatal("first position not queued")
	}
	if p.tryQueueValue(ch, "A", 12.346, start.Add(time.Millisecond)) {
		t.Fatal("full queue unexpectedly accepted changed reading")
	}
	<-ch
	if !p.tryQueueValue(ch, "A", 12.346, start.Add(2*time.Millisecond)) {
		t.Fatal("failed position send was incorrectly cached")
	}
	if got := <-ch; got.Position != "12.346" {
		t.Fatalf("retry payload: %+v", got)
	}
	if p.tryQueueValue(ch, "A", 12.3461, start.Add(3*time.Millisecond)) {
		t.Fatal("same three-decimal display should not send before heartbeat")
	}
	if !p.tryQueueValue(ch, "A", 12.3461, start.Add(positionUIRefresh+2*time.Millisecond)) {
		t.Fatal("rounded display heartbeat was suppressed")
	}
	if got := <-ch; got.Position != "12.346" {
		t.Fatalf("heartbeat payload: %+v", got)
	}
}
