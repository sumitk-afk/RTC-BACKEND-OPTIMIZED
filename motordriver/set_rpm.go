package motordriver

/*
#cgo CFLAGS: -g -Wall -I/opt/etherlab/include -I${SRCDIR}/..
#cgo LDFLAGS: -L${SRCDIR}/.. -L/opt/etherlab/lib/ -lethercatinterface -lethercat
#include "ethercatinterface.h"
*/
import "C"

import (
	"EtherCAT/channels"
	dt "EtherCAT/datatypes"
	logger "EtherCAT/logger"
	"fmt"
	"math"
	"time"
)

// profileVelocityScaler is an optional HAL capability for drives whose 0x6081
// Profile Velocity units differ from their 0x60FF jog velocity units.
type profileVelocityScaler interface {
	ScaleProfileVelocity(scaledRPM int, dev *MasterDevice) uint32
}

func isA6FeedDrive(d *MasterDevice) bool {
	switch d.Driver.(type) {
	case A6Minas, *A6Minas:
		return true
	}
	return false
}

// scaleFeedVelocity retains the existing truncation of fractional jog feeds
// while preventing invalid float conversions and signed PDO overflow.
func scaleFeedVelocity(rpmConst int, feed float64) (int32, error) {
	if rpmConst <= 0 || !dt.ValidJogFeed(feed) {
		return 0, fmt.Errorf("invalid velocity scaling: rpm_const=%d feed=%v", rpmConst, feed)
	}
	scaled := float64(rpmConst) * feed
	if scaled > math.MaxInt32 || (feed > 0 && scaled < 1) {
		return 0, fmt.Errorf("velocity setpoint outside usable signed 32-bit range")
	}
	return int32(scaled), nil
}

// setRpm is called with motionMu owned by its caller. Only the program
// action handler may acknowledge a program command; zero reference and step
// have separate completion mechanisms.
func setRpm(d *MasterDevice, rpm int) error {
	if d == nil || !IsPDOActive() || !d.PdoJogReady {
		return fmt.Errorf("setRpm: PDO not active or RxPDO not ready")
	}
	if rpm < 1 || rpm > 20 {
		return fmt.Errorf("Feed rate value must be within 1 to 20")
	}
	if channels.ResetActive() || channels.EmergencyActive() || nativeLiveTransportInhibited() {
		return fmt.Errorf("setRpm: motion transport unavailable or emergency/reset active")
	}
	if d.IsJogEnabled() || d.IsPosEnabled() {
		return fmt.Errorf("setRpm: drive %s is moving", d.Name)
	}
	scaled, err := scaleFeedVelocity(d.Device.RPMConst, float64(rpm))
	if err != nil {
		return err
	}
	profileVel := uint32(scaled)
	if scaler, ok := d.Driver.(profileVelocityScaler); ok {
		profileVel = scaler.ScaleProfileVelocity(int(scaled), d)
	}
	if profileVel == 0 {
		return fmt.Errorf("setRpm: profile velocity must be positive")
	}

	// The other HALs currently have no registered dynamic profile velocity
	// request. Retain their existing startup-configured PP behavior until
	// their hardware-specific units and mailbox support are validated.
	if !nativeLiveActive.Load() && (!d.PdoVelSdoReady || d.PdoVelSdoReq == nil) {
		if isA6FeedDrive(d) || d.PdoVelSdoReady || d.PdoVelSdoReq != nil {
			return fmt.Errorf("setRpm: 0x6081 request not ready for %s", d.Name)
		}
		logger.Warn("[FEED] drive ", d.Name, ": dynamic PP feed unsupported; retaining configured profile velocity")
		d.desiredTargetVelocity.Store(scaled)
		return nil
	}

	return applyAcknowledgedVelocity(d, scaled, profileVel, writeProfileVelocity)
}

// Separate the acknowledgement boundary from the hardware call for tests.
// On any transport error the cached velocity is left unchanged.
func applyAcknowledgedVelocity(d *MasterDevice, scaled int32, profileVel uint32, write func(*MasterDevice, uint32) error) error {
	stamp, emergency := channels.ResetStamp(), channels.EmergencySeq()
	d.profileVelocityUncertain.Store(true)
	if err := write(d, profileVel); err != nil {
		return fmt.Errorf("setRpm: drive %s 0x6081: %w", d.Name, err)
	}
	if channels.ResetActive() || channels.EmergencyActive() || nativeLiveTransportInhibited() ||
		channels.ResetStamp() != stamp || channels.EmergencySeq() != emergency {
		return fmt.Errorf("setRpm: acknowledgement received during cancellation")
	}
	d.desiredTargetVelocity.Store(scaled)
	d.profileVelocityUncertain.Store(false)
	return nil
}

func writeProfileVelocity(d *MasterDevice, profileVel uint32) error {
	if nativeLiveActive.Load() {
		if err := nativeLiveWriteSDO(d, nativeLiveSDOVelocity, profileVel); err != nil {
			return err
		}
		logger.Info("[PDO-NATIVE-LIVE] 0x6081 acknowledged: ", profileVel)
		return nil
	}

	// Legacy async request. Do not accept a SUCCESS left over from a
	// previous write: require BUSY for the newly armed request first.
	seenBusy := false
	armed := false
	for i := 0; i < 10; i++ {
		if !nativeMasterAccess.enter() {
			return fmt.Errorf("master stopping or retired")
		}
		rc := int(C.trigger_profile_vel_request(d.PdoVelSdoReq, C.uint32_t(profileVel)))
		nativeMasterAccess.leave()
		if rc == 0 || rc == 1 {
			armed, seenBusy = true, rc == 1
			break
		}
		if rc != -16 {
			return fmt.Errorf("could not arm profile velocity request: rc=%d", rc)
		}
		time.Sleep(5 * time.Millisecond)
	}
	if !armed {
		return fmt.Errorf("profile velocity request busy")
	}

	// Match the configured SDO timeout (500ms), with a small polling margin.
	deadline := time.Now().Add(550 * time.Millisecond)
	for time.Now().Before(deadline) {
		if !nativeMasterAccess.enter() {
			return fmt.Errorf("master stopping or retired")
		}
		state := int(C.get_profile_vel_state(d.PdoVelSdoReq))
		nativeMasterAccess.leave()
		acknowledged, err := profileVelocityAck(state, &seenBusy)
		if err != nil {
			return err
		}
		if acknowledged {
			logger.Info("[PDO] 0x6081 acknowledged: ", profileVel)
			return nil
		}
		time.Sleep(time.Millisecond)
	}
	return fmt.Errorf("profile velocity acknowledgement timed out")
}

// A stale SUCCESS is not an acknowledgement of the current request.
func profileVelocityAck(state int, seenBusy *bool) (bool, error) {
	switch state {
	case 2:
		*seenBusy = true
	case 1:
		return *seenBusy, nil
	case -1, -2:
		return false, fmt.Errorf("profile velocity request failed: state=%d", state)
	}
	return false, nil
}
