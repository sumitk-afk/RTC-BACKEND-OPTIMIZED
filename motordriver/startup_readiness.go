package motordriver

/*
#include <ecrt.h>
static int startup_slave_operational(ec_slave_config_t *sc) {
    ec_slave_config_state_t state = {0};
    if (!sc) return 0;
    ecrt_slave_config_state(sc, &state);
    return state.online && state.operational && state.al_state == 0x08;
}
*/
import "C"

import (
	"fmt"
	"time"

	"EtherCAT/channels"
	ethercatDevice "EtherCAT/ethercatdevicedatatypes"
	"EtherCAT/logger"
)

const (
	startupBusTimeout = 30 * time.Second
	startupProbeInterval = 250 * time.Millisecond
	startupStableSamples = 3
)

func startupSlaveAt(scanned []SlaveOnBus, position int) (SlaveOnBus, bool) {
	for _, slave := range scanned {
		if slave.Position == position {
			return slave, true
		}
	}
	return SlaveOnBus{}, false
}

// Zero is Not Ready To Switch On, not proof of usable mailbox/PDO data.
// Fault is a real state; accepting it for communication does NOT enable motion.
func startupStatusKnown(sw uint16) bool {
	switch sw & 0x004F {
	case 0x0040, 0x0008:
		return true
	}
	switch sw & 0x006F {
	case 0x0021, 0x0023, 0x0027, 0x0007:
		return true
	}
	return false
}

func startupBusMatches(scanned []SlaveOnBus, configured []ethercatDevice.Device) error {
	for _, dev := range configured {
		found, ok := startupSlaveAt(scanned, dev.ID)
		if !ok {
			return fmt.Errorf("axis %s position %d not discovered", dev.Name, dev.ID)
		}
		if found.VendorID == 0 || found.ProductCode == 0 {
			return fmt.Errorf("axis %s identity not ready", dev.Name)
		}
		if dev.DriveType != "auto" && dev.VendorID != 0 &&
			(found.VendorID != uint32(dev.VendorID) || found.ProductCode != uint32(dev.ProductCode)) {
			return fmt.Errorf("axis %s identity mismatch at position %d: found %08X/%08X, expected %08X/%08X",
				dev.Name, dev.ID, found.VendorID, found.ProductCode, dev.VendorID, dev.ProductCode)
		}
	}
	return nil
}

// Releasing an unsuccessful reservation lets the kernel master continue discovery
// in idle phase. Never keep a claimed, empty bus and blindly download SDOs.
func waitForStartupBus(configured []ethercatDevice.Device) (*C.ec_master_t, []SlaveOnBus, error) {
	deadline := time.Now().Add(startupBusTimeout)
	var lastErr error
	for time.Now().Before(deadline) {
		master, err := RequestMaster(configured[0])
		if err != nil || master == nil {
			lastErr = fmt.Errorf("master unavailable: %v", err)
		} else {
			scanned, scanErr := ScanBus(master)
			if scanErr == nil {
				scanErr = startupBusMatches(scanned, configured)
			}
			if scanErr == nil {
				for sample := 0; sample < startupStableSamples; sample++ {
					if !time.Now().Before(deadline) {
						scanErr = fmt.Errorf("discovery readiness deadline exceeded")
						break
					}
					var state C.ec_master_state_t
					C.ecrt_master_state(master, &state)
					if int(state.slaves_responding) < len(configured) {
						scanErr = fmt.Errorf("only %d slaves responding", uint(state.slaves_responding))
						break
					}
					for _, dev := range configured {
						sw, readErr := sdoReadStatusword(master, dev.ID)
						if readErr != nil || !startupStatusKnown(sw) {
							scanErr = fmt.Errorf("axis %s mailbox not ready sw=0x%04X: %v", dev.Name, sw, readErr)
							break
						}
					}
					if scanErr != nil {
						break
					}
					if sample+1 < startupStableSamples {
						time.Sleep(startupProbeInterval)
					}
				}
			}
			if scanErr == nil {
				logger.Info("[STARTUP] phase=MAILBOX_READY — all configured drives responded to statusword probes")
				return master, scanned, nil
			}
			lastErr = scanErr
			C.ecrt_release_master(master)
		}
		logger.Warn("[STARTUP] waiting for EtherCAT: ", lastErr)
		time.Sleep(startupProbeInterval)
	}
	return nil, nil, fmt.Errorf("startup bus readiness timeout (%v): %v", startupBusTimeout, lastErr)
}

// Execute the selected profile's startup operation with checked results. No
// fallback is allowed for a mandatory configured write or read.
func startupSDOOperation(dev *MasterDevice, name string, skipControlword bool) error {
	op, err := GetEtherCATOperation(name, dev.Device.AddressConfigName)
	if err != nil {
		return fmt.Errorf("startup %s %s: %w", dev.Name, name, err)
	}
	for _, step := range op.Steps {
		if skipControlword && step.Address == 0x6040 {
			continue
		}
		if step.Action == "read" {
			_, err = SDOUpload2(dev.Master, dev.Position, step)
		} else {
			err = SDODownload(dev.Master, dev.Position, step)
		}
		if err != nil {
			return fmt.Errorf("startup %s %s step %q (0x%04X:%02X): %w", dev.Name, name, step.Name, step.Address, step.SubIndex, err)
		}
	}
	return nil
}

func startupSafeState(sw uint16) bool {
	return sw&0x006F == 0x0021 || sw&0x004F == 0x0040
}

// Default-deny startup policy: only documented, unambiguous resettable
// communication/power alarms for the A6 profiles. 603F may report just the
// main alarm number; do not auto-reset mixed-clearability groups (85/88),
// encoder/absolute-reference faults, safety alarms, or unknown drive codes.
func startupFaultResetEligible(driveType string, code int) bool {
	if driveType != "a6_minas" || code <= 0 || code > 0xFFFF {
		return false
	}
	if code == 0xA000 { // A6 alarm 81.7
		return true
	}
	switch normalizeErrorCode(code) {
	case 11, 12, 13, 80, 81:
		return true
	}
	return false
}

// These inputs use the existing A6 active-low mapping (POT, NOT, ALMIN).
// Missing or asserted input feedback must never grant automatic reset.
// This is a software guard, not a replacement for the physical safety chain.
func startupA6ResetInputsClear(di uint32) bool {
	const required = (1 << 1) | (1 << 2) | (1 << 4)
	return di&required == required
}

func startupResetInputsClear(dev *MasterDevice) bool {
	if channels.EmergencyActive() || dev.Device.DriveType != "a6_minas" {
		return false
	}
	op, err := GetEtherCATOperation("readinputsignal", dev.Device.AddressConfigName)
	if err != nil || len(op.Steps) != 1 {
		return false
	}
	step := op.Steps[0]
	if step.Address != 0x4F25 || step.SubIndex != 0 || step.DataType != "U32" || step.Action != "read" {
		return false
	}
	di, err := SDOUpload2(dev.Master, dev.Position, step)
	return err == nil && startupA6ResetInputsClear(uint32(di)) && !channels.EmergencyActive()
}

// One attempt during the first preparation pass only, before cyclic PDOs
// start. The reset signal never contains switch-on/enable-operation bits.
// A completed SDO write is NOT proof that the drive cleared its alarm.
func tryStartupFaultReset(dev *MasterDevice, sw uint16) (uint16, error) {
	code, ok := readDriveErrorCodeSDO(dev)
	if ok && code != 0 {
		RecordFault(dev.Name, uint16(code), sw)
	}
	if !ok || !startupFaultResetEligible(dev.Device.DriveType, code) ||
		dev.Driver == nil || dev.Driver.FaultResetControlword() != 0x0080 ||
		!startupResetInputsClear(dev) {
		logger.Warn("[STARTUP] axis=", dev.Name, " automatic fault reset not permitted; code=", code)
		return sw, nil
	}
	// Verify the same alarm and stable Fault state immediately before reset.
	time.Sleep(100 * time.Millisecond)
	confirmed, ok := readDriveErrorCodeSDO(dev)
	current, err := sdoReadStatusword(dev.Master, dev.Position)
	if err != nil || !startupStatusKnown(current) {
		return current, fmt.Errorf("startup %s fault confirmation sw=0x%04X: %v", dev.Name, current, err)
	}
	if !ok || confirmed != code || current&0x004F != 0x0008 || !startupResetInputsClear(dev) {
		return current, nil
	}
	logger.Info(fmt.Sprintf("[STARTUP] axis=%s phase=FAULT_RESET_ATTEMPT code=0x%04X sw=0x%04X", dev.Name, code, current))
	if err := sdoWriteControlword(dev.Master, dev.Position, 0x0000); err != nil {
		return current, err
	}
	time.Sleep(50 * time.Millisecond)
	// Recheck the fault and safety inputs after lowering bit 7.
	confirmed, ok = readDriveErrorCodeSDO(dev)
	current, err = sdoReadStatusword(dev.Master, dev.Position)
	if err != nil || !startupStatusKnown(current) {
		return current, fmt.Errorf("startup %s pre-pulse status sw=0x%04X: %v", dev.Name, current, err)
	}
	if !ok || confirmed != code || current&0x004F != 0x0008 || !startupResetInputsClear(dev) {
		return current, nil
	}
	pulseErr := sdoWriteControlword(dev.Master, dev.Position, 0x0080)
	time.Sleep(100 * time.Millisecond)
	// Always lower the reset bit, even if the pulse reported an error.
	lowErr := sdoWriteControlword(dev.Master, dev.Position, 0x0000)
	if pulseErr != nil || lowErr != nil {
		return current, fmt.Errorf("startup %s reset pulse error: high=%v low=%v", dev.Name, pulseErr, lowErr)
	}

	deadline := time.Now().Add(3 * time.Second)
	stableSafe, stableFault := 0, 0
	for time.Now().Before(deadline) {
		current, err = sdoReadStatusword(dev.Master, dev.Position)
		if err == nil && startupSafeState(current) {
			stableSafe++
			stableFault = 0
			if stableSafe >= startupStableSamples {
				logger.Info(fmt.Sprintf("[STARTUP] axis=%s phase=FAULT_RESET_CONFIRMED previous_code=0x%04X sw=0x%04X", dev.Name, code, current))
				return current, nil
			}
		} else if err == nil && current&0x004F == 0x0008 {
			stableSafe = 0
			stableFault++
		} else {
			stableSafe, stableFault = 0, 0
		}
		time.Sleep(100 * time.Millisecond)
	}
	if stableFault >= startupStableSamples {
		logger.Warn("[STARTUP] axis=", dev.Name, " phase=FAULT_RESET_NOT_CLEARED; retaining active fault")
		return current, nil
	}
	return current, fmt.Errorf("startup %s reset outcome not confirmed sw=0x%04X: %v", dev.Name, current, err)
}

func prepareStartupDrive(dev *MasterDevice, allowFaultReset bool) error {
	sw, err := sdoReadStatusword(dev.Master, dev.Position)
	if err != nil || !startupStatusKnown(sw) {
		return fmt.Errorf("startup %s status unavailable sw=0x%04X: %v", dev.Name, sw, err)
	}
	if sw&0x0008 != 0 && allowFaultReset {
		sw, err = tryStartupFaultReset(dev, sw)
		if err != nil {
			return err
		}
	}
	if sw&0x0008 != 0 {
		notifySetupDriveFault(dev)
		logger.Warn("[STARTUP] axis ", dev.Name, " faulted; awaiting explicit operator recovery")
		return nil
	}
	// Shutdown remains separate from fault reset; never enable the servo
	// during pre-activation preparation.

	if sw&0x006F == 0x0007 {
		if err := sdoWriteControlword(dev.Master, dev.Position, 0); err != nil {
			return err
		}
	}
	if err := startupSDOOperation(dev, "fastPowerOff", false); err != nil {
		return err
	}
	deadline := time.Now().Add(3 * time.Second)
	for time.Now().Before(deadline) {
		sw, err = sdoReadStatusword(dev.Master, dev.Position)
		if err == nil {
			if sw&0x0008 != 0 {
				notifySetupDriveFault(dev)
				return nil
			}
			if startupSafeState(sw) {
				logger.Info(fmt.Sprintf("[STARTUP] axis=%s safe PDS sw=0x%04X", dev.Name, sw))
				return nil
			}
		}
		time.Sleep(50 * time.Millisecond)
	}
	return fmt.Errorf("startup axis %s did not confirm servo-off state sw=0x%04X: %v", dev.Name, sw, err)
}

// Communication ready is distinct from motion ready. A valid fault state is
// accepted so the HMI can expose it and allow explicit recovery; a clamped
// axis is intentionally servo OFF. Unknown or stale status is never accepted.
func startupPDOStateOK(sw uint16, hold bool) bool {
	if sw&0x004F == 0x0008 {
		return true
	}
	if hold {
		return startupSafeState(sw)
	}
	return sw&0x006F == 0x0027
}

func waitStartupPDO(devices []*MasterDevice, enableStandby bool, timeout time.Duration) error {
	deadline := time.Now().Add(timeout)
	stable := 0
	var reason string
	for time.Now().Before(deadline) {
		ready := len(devices) > 0
		for _, dev := range devices {
			// Check the slave state before the cached PDO sample so SAFEOP
			// is not mistaken for an active process-data connection.
			var op bool
			if nativeLiveActive.Load() { op = dev.nativePDOOperational.Load() && !nativeLiveInhibited.Load() } else { op = C.startup_slave_operational(dev.SlaveConfig) != 0 }
			sw := uint16(dev.PDOStatus.Load())
			hold := !enableStandby || startupClampHoldWanted(dev)
			if !op || !freshCompletePDO(dev) || !startupPDOStateOK(sw, hold) {
				reason = fmt.Sprintf("axis=%s OP=%v sw=0x%04X wc=%s hold=%v", dev.Name, op, sw, wcName(int(dev.pdoWKCLastState.Load())), hold)
				ready = false
				break
			}
		}
		if ready {
			stable++
			if stable >= startupStableSamples {
				return nil
			}
		} else {
			stable = 0
		}
		time.Sleep(20 * time.Millisecond)
	}
	return fmt.Errorf("startup PDO feedback/state timeout after %v: %s", timeout, reason)
}
