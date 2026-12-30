//go:build unit

package motordriver

// Unit tests for setRpm's guard clauses and non-cgo branches.
//
// The Profile Velocity SDO branch (masterDevice.PdoVelSdoReady && PdoVelSdoReq
// != nil) calls C.trigger_profile_vel_request / C.get_profile_vel_state and
// needs a real ec_sdo_request_t — left PdoVelSdoReq nil in every test here so
// that branch is never entered; this is a valid production state too
// (PdoVelSdoReady only ever gets set true alongside a real request).

import (
	"testing"
	"errors"
	"math"
	"EtherCAT/channels"
	dt "EtherCAT/datatypes"
	"EtherCAT/motordriver/statusnotifier"

	ethercatDevice "EtherCAT/ethercatdevicedatatypes"
)

// ─── PDO not active / RxPDO not ready guard ───────────────────────────────────

func TestSetRpm_PDONotActive_ReturnsError(t *testing.T) {
	setPDOInactive(t)
	d := stubDevice("A")
	d.PdoJogReady = true

	if err := setRpm(d, 100); err == nil {
		t.Fatal("PDO not active: expected error, got nil")
	}
}

func TestSetRpm_PdoJogNotReady_ReturnsError(t *testing.T) {
	activatePDO(t)
	d := stubDevice("A")
	d.PdoJogReady = false

	if err := setRpm(d, 100); err == nil {
		t.Fatal("PdoJogReady=false: expected error, got nil")
	}
}

// Legacy HAL compatibility: no dynamic PP request registered in this baseline.

func TestSetRpm_PositiveRPM_CachesScaledVelocity(t *testing.T) {
	activatePDO(t)
	d := stubDevice("A")
	d.PdoJogReady = true
	d.Device = ethercatDevice.Device{RPMConst: 100}

	if err := setRpm(d, 5); err != nil {
		t.Fatalf("unexpected error: %v", err)
	}
	if got := d.desiredTargetVelocity.Load(); got != 500 {
		t.Errorf("desiredTargetVelocity = %d, want 500 (100*5)", got)
	}
}

func TestPhase4KInvalidFeedDoesNotChangeVelocity(t *testing.T) {
	activatePDO(t)
	d := stubDevice("A")
	d.PdoJogReady = true
	d.Device.RPMConst = 100
	d.desiredTargetVelocity.Store(123)
	for _, feed := range []int{0, -5, 21} {
		if err := setRpm(d, feed); err == nil {
			t.Errorf("feed %d accepted", feed)
		}
	}
	d.Device.RPMConst = 0
	if err := setRpm(d, 5); err == nil { t.Error("zero RPMConst accepted") }
	if got := d.desiredTargetVelocity.Load(); got != 123 {
		t.Errorf("velocity changed to %d after rejected request", got)
	}
}

func TestPhase4KA6RequiresVelocityRequest(t *testing.T) {
	activatePDO(t)
	d := stubDevice("A")
	d.Driver = A6Minas{}
	d.PdoJogReady = true
	d.Device.RPMConst = 100000
	d.desiredTargetVelocity.Store(42)
	for _, ready := range []bool{false, true} {
		d.PdoVelSdoReady = ready
		if err := setRpm(d, 5); err == nil {
			t.Errorf("missing SDO object accepted, ready=%v", ready)
		}
	}
	if d.desiredTargetVelocity.Load() != 42 { t.Fatal("unacknowledged velocity cached") }
}

func TestPhase4KLegacyHALConfiguredSpeedCompatibility(t *testing.T) {
	activatePDO(t)
	d := stubDevice("A")
	d.Driver = DeltaASDA2E{}
	d.PdoJogReady = true
	d.Device.RPMConst = 100
	if err := setRpm(d, 10); err != nil { t.Fatal(err) }
	if d.desiredTargetVelocity.Load() != 1000 { t.Fatal("legacy target velocity changed") }
}

func TestPhase4KFeedScaling(t *testing.T) {
	for _, tc := range []struct { constant int; feed float64; want int32 }{
		{100000, 5, 500000}, {100000, 10, 1000000},
		{100000, 20, 2000000}, {120000, 5, 600000},
		{100000, 1.125, 112500}, {100, 0, 0},
	} {
		got, err := scaleFeedVelocity(tc.constant, tc.feed)
		if err != nil || got != tc.want {
			t.Errorf("scale %d x %v = %d, %v; want %d", tc.constant, tc.feed, got, err, tc.want)
		}
	}
	for _, tc := range []struct { constant int; feed float64 }{
		{0, 5}, {-1, 5}, {math.MaxInt32, 20}, {100, -1},
		{100, math.NaN()}, {100, math.Inf(1)}, {100, 21}, {1, 0.1},
	} {
		if _, err := scaleFeedVelocity(tc.constant, tc.feed); err == nil {
			t.Errorf("invalid scale accepted: %+v", tc)
		}
	}
}

func TestPhase4KAcknowledgementBoundary(t *testing.T) {
	d := stubDevice("A")
	d.desiredTargetVelocity.Store(123)
	failed := errors.New("simulated mailbox timeout")
	err := applyAcknowledgedVelocity(d, 500, 600, func(got *MasterDevice, v uint32) error {
		if got != d || v != 600 { t.Fatal("wrong drive or profile velocity") }
		if d.desiredTargetVelocity.Load() != 123 { t.Fatal("cache changed before ACK") }
		return failed
	})
	if !errors.Is(err, failed) || d.desiredTargetVelocity.Load() != 123 || !d.profileVelocityUncertain.Load() {
		t.Fatalf("error not propagated or cache changed: %v", err)
	}
	err = applyAcknowledgedVelocity(d, 500, 600, func(*MasterDevice, uint32) error { return nil })
	if err != nil || d.desiredTargetVelocity.Load() != 500 || d.profileVelocityUncertain.Load() {
		t.Fatalf("ACK did not commit velocity: %v", err)
	}
}

func TestPhase4KProgramFeedFailureCancelsRun(t *testing.T) {
	channels.ClearEmergency()
	t.Cleanup(channels.ClearEmergency)
	// No PDO access: reject before a mailbox can be armed.
	setPDOInactive(t)
	d := stubDevice("A")
	restore := setMasterDevicesForTest(d)
	defer restore()
	defer statusnotifier.AlarmCleared()
	run := dt.ExecController.Begin()
	defer dt.ExecController.Finish(run)
	channels.OpenWaitChannel()
	handleProgramFeed(channels.DriverAction{Action: channels.SET_RPM, Value: "5", ProgramRunID: run})
	if dt.ExecController.IsCurrent(run) { t.Fatal("failed feed left program running") }
	if channels.WaitProgramCompletion(func() bool { return !dt.ExecController.IsCurrent(run) }) {
		t.Fatal("failed feed released as successful")
	}
}

// setPDOInactive sets pdoActive=false for the duration of a test and restores
// the previous value on cleanup. Complements the package's existing
// activatePDO(t) helper (which only ever sets true) for tests that need to
// explicitly exercise the "PDO not active" guard from a clean state.
func setPDOInactive(t *testing.T) {
	t.Helper()
	prev := pdoActive.Load()
	pdoActive.Store(false)
	t.Cleanup(func() { pdoActive.Store(prev) })
}

func TestPhase4KLegacyAckRejectsStaleSuccess(t *testing.T) {
	seenBusy := false
	if ack, err := profileVelocityAck(1, &seenBusy); ack || err != nil {
		t.Fatal("old success accepted")
	}
	if ack, err := profileVelocityAck(2, &seenBusy); ack || err != nil {
		t.Fatal("busy treated as completion")
	}
	if ack, err := profileVelocityAck(1, &seenBusy); !ack || err != nil {
		t.Fatal("new success rejected")
	}
	if ack, err := profileVelocityAck(-1, &seenBusy); ack || err == nil {
		t.Fatal("mailbox error treated as success")
	}
}

func TestPhase4KCancelledAcknowledgementDoesNotCache(t *testing.T) {
	channels.ClearEmergency()
	t.Cleanup(channels.ClearEmergency)
	d := stubDevice("A")
	d.desiredTargetVelocity.Store(42)
	err := applyAcknowledgedVelocity(d, 500, 500, func(*MasterDevice, uint32) error {
		// Even a reset/emergency latch cleared before acknowledgement
		// must invalidate this request's cached velocity update.
		channels.TriggerEmergency()
		channels.ClearEmergency()
		return nil
	})
	if err == nil || d.desiredTargetVelocity.Load() != 42 {
		t.Fatalf("cancelled acknowledgement committed: %v", err)
	}
}

func TestPhase4KUncertainVelocityBlocksPositioning(t *testing.T) {
	d := stubDevice("A")
	d.profileVelocityUncertain.Store(true)
	if err := runPositionMove(d, positionMove{}); err == nil {
		t.Fatal("position command accepted with unknown profile velocity")
	}
}
