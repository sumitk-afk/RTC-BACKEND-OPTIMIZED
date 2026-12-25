package motordriver

/*
#include <ecrt.h>
#include "ethercatinterface.h"
*/
import "C"

import (
	parser "EtherCAT/configparser"
	ethercatDevice "EtherCAT/ethercatdevicedatatypes"
	"EtherCAT/logger"
	"EtherCAT/motordriver/statusnotifier"
	settings "EtherCAT/settings"
	"fmt"
	"strings"
	"sync"
	"time"
)

var driverConnectionStatus = "ERROR"
var driverConnectionMu sync.RWMutex

func setDriverConnectionStatus(status string) {
	driverConnectionMu.Lock()
	driverConnectionStatus = status
	driverConnectionMu.Unlock()
}

// masterDevices is a slice of POINTERS so that PDO flags set by SetupPDOPosition
// (e.g. PdoReady, PdoJogReady, OffControlWord …) are visible to every goroutine
// that holds a reference to the same device.  The old []MasterDevice (value slice)
// meant that goroutines launched with a copy never saw the flags written by
// SetupPDOPosition, so device.PdoReady was always false inside pollDrivePositionProcess.
var masterDevices []*MasterDevice

var ethercatAddressMapping map[string]ethercatDevice.Ethercat

// pdoLayoutMap stores the parsed PDO layout for each drive config file.
// Key is AddressConfigName (e.g. "delta_asda2e"), same key as ethercatAddressMapping.
// Populated in InitMaster() from the pdo: section of each drive YAML.
// Used by SetupPDOPosition() (Phase 3) to drive the generic C registration engine.
var pdoLayoutMap map[string]*PDOLayout

// ============================================================
// Phase 5 — Bus Scanning
//
// ScanBus queries the IgH master for every slave physically
// present on the EtherCAT wire. Safe to call before activation.
//
// ValidateBusConfig compares the scanned bus against what
// device-configuration.yml expects. Returns a joined error
// string listing every mismatch, or "" if everything matches.
//
// WHY THIS EXISTS:
//   Before Phase 5, a misconfigured vendor-id or product-code
//   in device-configuration.yml caused ecrt_master_slave_config()
//   to silently return nil — the PDO registration then produced
//   all-zero offsets, the drive never reached Operation Enabled,
//   and the only clue was a cryptic "ecrt_domain_data returned nil"
//   message deep in the startup log.
//
//   Phase 5 catches the mismatch before any SDO writes happen and
//   prints a clear message:
//     "Axis A: expected Delta 0x000001DD/0x10305070 at position 0,
//      found Panasonic 0x0000066F/0x535300A1"
// ============================================================

// SlaveOnBus holds the identity of one physically detected slave.
type SlaveOnBus struct {
	Position    int
	Alias       int
	VendorID    uint32
	ProductCode uint32
	Name        string
}

// ScanBus returns a slice of SlaveOnBus describing every slave
// the IgH master can see. Returns an error only on a C call failure;
// an empty slice means no slaves were detected (link down or all off).
func ScanBus(master *C.ec_master_t) ([]SlaveOnBus, error) {
	const maxSlaves = 32
	var state C.ec_master_state_t
	C.ecrt_master_state(master, &state)
	limit := int(state.slaves_responding)
	if limit == 0 {
		return nil, nil
	}
	if limit > maxSlaves {
		return nil, fmt.Errorf("ScanBus: %d responding slaves exceeds supported maximum %d", limit, maxSlaves)
	}
	buf := make([]C.BusSlaveInfo, limit)
	count := int(C.scan_bus(master, &buf[0], C.int(limit)))
	if count < 0 {
		return nil, fmt.Errorf("ScanBus: scan_bus returned error %d", count)
	}

	result := make([]SlaveOnBus, count)
	for i := 0; i < count; i++ {
		result[i] = SlaveOnBus{
			Position:    int(buf[i].position),
			Alias:       int(buf[i].alias),
			VendorID:    uint32(buf[i].vendor_id),
			ProductCode: uint32(buf[i].product_code),
			Name:        C.GoString(&buf[i].name[0]),
		}
	}
	return result, nil
}

// ValidateBusConfig compares scanned slaves against configured devices.
//
// Matching rule: configured device at index N is expected at ring
// position N (0-based). vendor-id and product-code must match exactly.
//
// Reports:
//   - Configured devices with no matching slave on the bus
//   - Slaves at the expected position but with wrong vendor/product
//   - Extra slaves on the bus beyond what is configured (warning only)
//
// Returns "" if everything matches, or a newline-joined error string.
func ValidateBusConfig(scanned []SlaveOnBus, configured []ethercatDevice.Device) string {
	var errs []string

	for _, dev := range configured {
		expectedPos := dev.ID

		found, ok := startupSlaveAt(scanned, expectedPos)
		if !ok {
			errs = append(errs, fmt.Sprintf(
				"Axis %s (pos %d): NOT FOUND on bus vendor=0x%08X product=0x%08X",
				dev.Name, expectedPos, uint32(dev.VendorID), uint32(dev.ProductCode)))
			continue
		}


		if found.VendorID != uint32(dev.VendorID) || found.ProductCode != uint32(dev.ProductCode) {
			errs = append(errs, fmt.Sprintf(
				"Axis %s (pos %d): MISMATCH config=0x%08X/0x%08X bus=0x%08X/0x%08X name=%q",
				dev.Name, expectedPos,
				uint32(dev.VendorID), uint32(dev.ProductCode),
				found.VendorID, found.ProductCode, found.Name))
		} else {
			logger.Info(fmt.Sprintf(
				"[BUS-SCAN] Axis %s (pos %d): OK vendor=0x%08X product=0x%08X name=%q",
				dev.Name, expectedPos, uint32(dev.VendorID), uint32(dev.ProductCode), found.Name))
		}
	}

	for _, slave := range scanned {
		configuredPosition := false
		for _, dev := range configured {
			if dev.ID == slave.Position {
				configuredPosition = true
				break
			}
		}
		if !configuredPosition {
			logger.Warn(fmt.Sprintf("[BUS-SCAN] Extra slave pos=%d vendor=0x%08X product=0x%08X name=%q",
				slave.Position, slave.VendorID, slave.ProductCode, slave.Name))
		}
	}

	return strings.Join(errs, "; ")
}

// InitMaster brings up the shared EtherCAT master. Discovery and mailbox
// readiness precede writes; PDO feedback must be verified before listeners.
func InitMaster() error {
	return initMaster(false)
}

// InitNativePDOTest runs the usual discovery/mapping with the servo disabled.
// No listeners are started and the normal connection/admission gate stays closed.
func InitNativePDOTest() error {
	return initMaster(true)
}

// Diagnostic preflight bypasses the normal reset and fastPowerOff YAML
// sequences: only an explicit Disable Voltage controlword is permitted.
func prepareNativeTestDrive(dev *MasterDevice) error {
	sw, err := sdoReadStatusword(dev.Master, dev.Position)
	if err != nil || !startupStatusKnown(sw) {
		return fmt.Errorf("native test axis %s status unavailable sw=0x%04X: %v", dev.Name, sw, err)
	}
	if sw&0x004F == 0x0008 {
		logger.Warn(fmt.Sprintf("[PDO-NATIVE] axis=%s faulted sw=0x%04X; no reset attempted", dev.Name, sw))
		return nil
	}
	if err := sdoWriteControlword(dev.Master, dev.Position, 0); err != nil {
		return err
	}
	deadline := time.Now().Add(3 * time.Second)
	for time.Now().Before(deadline) {
		sw, err = sdoReadStatusword(dev.Master, dev.Position)
		if err == nil && (startupSafeState(sw) || sw&0x004F == 0x0008) {
			logger.Info(fmt.Sprintf("[PDO-NATIVE] axis=%s preactivation servo-off/fault sw=0x%04X", dev.Name, sw))
			return nil
		}
		time.Sleep(50 * time.Millisecond)
	}
	return fmt.Errorf("native test axis %s servo-off feedback timeout sw=0x%04X: %v", dev.Name, sw, err)
}

func initMaster(nativeTest bool) (initErr error) {
	pdoCyclicMu.Lock()
	defer pdoCyclicMu.Unlock()
	if pdoLifecycle.initAttempted || pdoLifecycle.run != nil || pdoLifecycle.retired {
		return fmt.Errorf("InitMaster: master initialization already attempted; process restart required")
	}
	pdoLifecycle.initAttempted = true
	setDriverConnectionStatus("ERROR")
	logger.Info("[STARTUP] phase=DISCOVERY — waiting for all configured drives")
	// 1. Reload persisted fault history from disk immediately
	LoadFaultHistory()

	ethercatAddressMapping = make(map[string]ethercatDevice.Ethercat)
	pdoLayoutMap = make(map[string]*PDOLayout)

	// 2. Read the initial device-configuration.yml (with "auto" and empty strings)
	devices, err := parser.ParseDeviceConfig()
	if err != nil {
		return err
	}

	if len(devices.Device) == 0 {
		return fmt.Errorf("InitMaster: no devices configured")
	}
	positions := make(map[int]bool)
	names := make(map[string]bool)
	configuredSettings := settings.GetAllSettings()
	for _, dev := range devices.Device {
		if dev.ID < 0 || dev.ID >= 32 || positions[dev.ID] || dev.Name == "" || names[dev.Name] {
			return fmt.Errorf("InitMaster: invalid/duplicate axis configuration name=%q position=%d", dev.Name, dev.ID)
		}
		positions[dev.ID] = true
		names[dev.Name] = true
		if _, ok := configuredSettings[dev.Name]; !ok {
			return fmt.Errorf("InitMaster: no machine settings for axis %s", dev.Name)
		}
	}

	// =================================================================
	// 3. AUTO-DISCOVERY PHASE (Moved UP!)
	// Request master and scan the bus BEFORE parsing individual YAMLs
	// =================================================================
	master0, scanned, reqErr := waitForStartupBus(devices.Device)
	if reqErr != nil {
		return reqErr
	}
	// Until StartPDOCyclic succeeds, startup owns the reservation. Thereafter
	// only the cyclic session may release it, even if PDO becomes inactive.
	pdoStarted := false
	defer func() {
		if initErr == nil {
			return
		}
		logger.Error("[STARTUP] initialization failed: ", initErr)
		if pdoStarted {
			for _, dev := range masterDevices {
				dev.pdoShutdownActive.Store(true)
			}
			stopPDOCyclicLocked()
		} else {
			pdoLifecycle.retired = true
			nativeMasterAccess.seal()
			if nativeMasterAccess.idle() {
				C.ecrt_release_master(master0)
				logger.Info("[PDO-LIFECYCLE] startup reservation released")
			} else {
				logger.Error("[PDO-LIFECYCLE] startup native access still in flight; master left to process teardown")
			}
		}
	}()
	{
		for i, dev := range devices.Device {
			if dev.DriveType == "auto" || dev.VendorID == 0 {
				found, ok := startupSlaveAt(scanned, dev.ID)
				if !ok {
					return fmt.Errorf("InitMaster: configured Axis %s at position %d but no physical drive found there", dev.Name, dev.ID)
				}

				logger.Info(fmt.Sprintf("[AUTO-DISCOVER] Axis %s (pos %d): Found hardware Vendor=0x%08X Product=0x%08X", dev.Name, dev.ID, found.VendorID, found.ProductCode))

				// Look up the profile based on the physical hardware
				profile, err := IdentifyDrive(found.VendorID, found.ProductCode)
				if err != nil {
					return fmt.Errorf("InitMaster: Auto-Discovery failed for Axis %s: %v", dev.Name, err)
				}

				// Inject the discovered parameters into memory dynamically!
				devices.Device[i].VendorID = int(found.VendorID)
				devices.Device[i].ProductCode = int(found.ProductCode)
				devices.Device[i].DriveType = profile.DriveType
				devices.Device[i].AddressConfigName = profile.AddressConfigName
				devices.Device[i].AddressConfigFile = profile.AddressConfigFile
				devices.Device[i].Alias = int(found.Alias)

				// Inject motion parameters from the drive YAML (motion: section).
				// RPMConst and DriveXRatio are drive-type facts — they live in the
				// drive YAML and are loaded by IdentifyDrive() via ParseMotionConfig().
				// This means device-configuration.yml no longer needs rpm-const or
				// drive-x-ratio. Swapping a physical drive auto-loads the correct values.
				if profile.Motion.RPMConst > 0 && profile.Motion.DriveXRatio > 0 {
					devices.Device[i].RPMConst = profile.Motion.RPMConst
					devices.Device[i].DriveXRatio = profile.Motion.DriveXRatio
					// Absolute encoder setup (Pr0.15 = 4 rework). Zero value when
					// the drive YAML has no absolute_encoder block.
					devices.Device[i].AbsEncoder = profile.Motion.AbsoluteEncoder.ToConfig()
					if devices.Device[i].AbsEncoder.Mode != 0 {
						logger.Info(fmt.Sprintf(
							"[AUTO-DISCOVER] Axis %s absolute encoder: Pr0.15=%d Pr6.88=%d modulo=%d counts verify=%v",
							dev.Name, devices.Device[i].AbsEncoder.Mode,
							devices.Device[i].AbsEncoder.MultiTurnUpperLimit,
							devices.Device[i].AbsEncoder.ModuloCounts,
							devices.Device[i].AbsEncoder.VerifyParameters))
					}
					logger.Info(fmt.Sprintf(
						"[AUTO-DISCOVER] Axis %s motion params injected — rpm_const=%d drive_x_ratio=%d",
						dev.Name, profile.Motion.RPMConst, profile.Motion.DriveXRatio))
				} else {
					// IdentifyDrive returned an error loading motion config.
					// Log clearly — the operator needs to add a motion: section
					// to the drive YAML before motion will work correctly.
					logger.Warn(fmt.Sprintf(
						"[AUTO-DISCOVER] Axis %s: motion: section missing or incomplete in %s — "+
							"rpm_const and drive_x_ratio will be 0. Add motion: section to the drive YAML.",
						dev.Name, profile.AddressConfigFile))
				}

				logger.Info(fmt.Sprintf("[AUTO-DISCOVER] Successfully mapped Axis %s to driver type: %s", dev.Name, profile.DriveType))
			}
		}

		// Now run the normal validation to ensure everything matches
		if mismatches := ValidateBusConfig(scanned, devices.Device); mismatches != "" {
			return fmt.Errorf("InitMaster: bus mismatch: %s", mismatches)
		}
	}

	// =================================================================
	// 4. PARSE INDIVIDUAL DRIVE YAMLS (Moved DOWN!)
	// Now dev.AddressConfigFile is safely populated with the discovered path.
	// =================================================================
	for _, dev := range devices.Device {
		if dev.RPMConst <= 0 || dev.DriveXRatio <= 0 {
			return fmt.Errorf("InitMaster: axis %s has invalid motion scaling", dev.Name)
		}
		address, parseErr := parser.ParseEthercatAddressConfig(dev.AddressConfigFile)
		if parseErr != nil {
			return parseErr
		}
		ethercatAddressMapping[dev.AddressConfigName] = address

		pdoLayout, layoutErr := ParsePDOLayout(dev.AddressConfigFile)
		if layoutErr != nil {
			return fmt.Errorf("startup PDO layout %s: %w", dev.Name, layoutErr)
		} else {
			if unknowns := ValidatePDOLayout(pdoLayout); len(unknowns) > 0 {
				for _, u := range unknowns {
					logger.Warn("[PDO-LAYOUT] Unknown entry name in",
						dev.AddressConfigName, ":", u)
				}
			}
			pdoLayoutMap[dev.AddressConfigName] = pdoLayout
			logger.Info("[PDO-LAYOUT] Stored layout for", dev.AddressConfigName,
				"— RxPDO:", len(pdoLayout.RxEntries()), "entries",
				"TxPDO:", len(pdoLayout.TxEntries()), "entries")
		}
	}

	// =================================================================
	// 5. CONFIGURE DRIVES AND START PDO
	// =================================================================
	//
	// FIX (Bug 4): Use dev.ID directly as Position instead of a separate
	// incrementing counter.
	//
	// The old code used a local `position` variable starting at 0 and
	// incremented it once per loop iteration. This assumed that devices
	// in device-configuration.yml are listed in strict ring-position order
	// with no gaps (0, 1, 2, ...). If the YAML ever has a gap — for example,
	// two drives at ring positions 0 and 2 with nothing at 1 — the second
	// drive would be registered at position 1 (wrong). IgH would call
	// ecrt_master_slave_config(master, 0, 1, ...) for a slave that does not
	// exist at that position, silently return nil, and the PDO setup for that
	// drive would fail with all-zero offsets and no useful error message.
	//
	// Using dev.ID directly ensures the C layer always targets the exact ring
	// position the operator configured in the YAML, regardless of listing order
	// or gaps between positions.
	for _, i := range devices.Device {
		SetMotorDriver(i.DriveType)
		masterDevice := &MasterDevice{
			Master:   master0,
			Position: i.ID, // FIX: use ring position from YAML, not a loop counter
			Name:     i.Name,
			Device:   i,
			Driver:   GetDriverForType(i.DriveType),
			AbsCfg:   i.AbsEncoder,
		}
		masterDevices = append(masterDevices, masterDevice)

		// A live, safe PDS state is required before writing targets or mode.
		// Attempt conditional recovery once; preserve any remaining fault.
		if nativeTest {
			if err := prepareNativeTestDrive(masterDevice); err != nil {
				return err
			}
		} else if err := prepareStartupDrive(masterDevice, true); err != nil {
			return err
		}
		if nativeTest {
			// Do not execute any profile-supplied controlword in the
			// diagnostic mode. The normal startup configuration is unchanged.
			if err := startupSDOOperation(masterDevice, "configure", true); err != nil {
				return err
			}
		} else if err := configureDriver(masterDevice); err != nil {
			return err
		}
		// Retain the profile's non-controlword startup I/O/mode steps.
		// The dedicated startup reset above owns the only automatic reset pulse.
		sw, err := sdoReadStatusword(master0, i.ID)
		if err != nil || !startupStatusKnown(sw) {
			return fmt.Errorf("startup axis %s status after configure unavailable sw=0x%04X: %v", i.Name, sw, err)
		}
		if !nativeTest && sw&0x0008 == 0 {
			if err := startupSDOOperation(masterDevice, "faultReset", true); err != nil {
				return err
			}
		}

		// Verify absolute encoder parameters while the mailbox is available.
		// Real mismatches still block positioning; communication failures are
		// retried before a new process attempt is requested.
		if absMsg := applyAbsoluteEncoderConfig(masterDevice); absMsg != "" {
			masterDevice.setAbsSetupError(absMsg)
			logger.Error("[ABS-MODE4] ", i.Name, ": ", absMsg)
			if strings.Contains(absMsg, "could not be read:") {
				// If a genuine fault is present, keep the UI alive for recovery
				// and keep the absolute positioning interlock set.
				sw, err := sdoReadStatusword(master0, i.ID)
				if err != nil || sw&0x0008 == 0 {
					return fmt.Errorf("startup absolute encoder communication %s: %s", i.Name, absMsg)
				}
			}
		}

		direction := "reverse"
		if settings.GetDriverSettings(masterDevice.Name).MotorDirection == 1 {
			direction = "nonreverse"
		}
		if err := startupSDOOperation(masterDevice, direction, nativeTest); err != nil {
			return err
		}
		if err := SetupPDOPosition(masterDevice); err != nil {
			return fmt.Errorf("startup PDO mapping %s: %w", i.Name, err)
		}
		if !masterDevice.PdoReady || !masterDevice.PdoRxReady || !masterDevice.PdoStatusReady {
			return fmt.Errorf("startup PDO mapping incomplete for %s", i.Name)
		}
		logger.Info("[STARTUP] phase=PDO_MAPPED axis=", i.Name)
	}

	// Verify shutdown/fault state immediately before activation. The existing
	// drive-specific standby and clamp handling stay in the cyclic task.
	for _, dev := range masterDevices {
		if nativeTest {
			if err := prepareNativeTestDrive(dev); err != nil {
				return err
			}
		} else if err := prepareStartupDrive(dev, false); err != nil {
			return err
		}
		dev.pdoShutdownActive.Store(true)
	}
	prepareStartupClampHold(masterDevices)
	if err := startPDOCyclicModeLocked(masterDevices, nativeTest); err != nil {
		return fmt.Errorf("startup PDO activation: %w", err)
	}
	pdoStarted = true
	if nativeTest {
		run := pdoLifecycle.run
		select {
		case <-run.nativeReady:
			logger.Info("[PDO-NATIVE] diagnostic ready: all axes OP with fresh servo-off/fault feedback; motion remains disabled")
			return nil
		case err := <-run.nativeFailed:
			return err
		case <-time.After(12 * time.Second):
			return fmt.Errorf("native diagnostic startup feedback timeout")
		}
	}
	logger.Info("[STARTUP] phase=PDO_WAIT — servo hold until complete feedback")
	if err := waitStartupPDO(masterDevices, false, 12*time.Second); err != nil {
		return err
	}
	// Preserve deliberate clamped/servo-off startup. Other axes enter the
	// existing CiA-402 standby state machine only after real PDO feedback.
	for _, dev := range masterDevices {
		dev.pdoShutdownActive.Store(startupClampHoldWanted(dev))
	}
	if err := waitStartupPDO(masterDevices, true, 12*time.Second); err != nil {
		return err
	}
	pdoOK := true
	logger.Info("[PDO] Cyclic task running. SDO access is now DISABLED.")

	// InitAposCorrection must be called AFTER StartPDOCyclic so that
	// dev.PDOPos.Load() returns the first real encoder value from the domain
	// (not zero). It detects whether the encoder sign flipped since the last
	// zero-reference and stores a per-device correction offset so
	// currentPosition() shows the correct angle after a power cycle.
	for _, dev := range masterDevices {
		if dev.PdoReady {
			InitAposCorrection(dev.Name)
		}
	}

	reportAbsoluteEncoderState(masterDevices)
	// Publish actual startup faults before opening command admission.
	for _, dev := range masterDevices {
		sw := uint16(dev.PDOStatus.Load())
		if sw&0x0008 != 0 {
			publishDriveFault(dev, int(dev.PDOErr.Load()), sw, "[STARTUP-FAULT]")
			statusnotifier.DriverStatus(dev.Name, "0")
		} else {
			statusnotifier.DriverStatus(dev.Name, "1")
		}
	}
	setDriverConnectionStatus("SUCCESS")
	initListeners(masterDevices, pdoOK)
	notifyStartupDriveFaults(masterDevices)
	if pdoOK {
		verifyStartupClamp(masterDevices)
	}

	time.Sleep(500 * time.Millisecond)
	logger.Info("[STARTUP] phase=COMMUNICATION_READY — drive faults/home interlocks remain active")
	return nil
}

// ForceReleaseMaster is retained for API compatibility. Never deactivate
// from another goroutine while the PDO worker may be inside IgH. Use the
// normal shutdown owner; on a timeout the process must exit instead.
func ForceReleaseMaster() {
	ShutdownMasters()
}

// waitForFaultClearSDO polls 0x6041 (statusword) via SDO until the fault bit
// (bit 3) clears, or the deadline expires.
//
// Must only be called before ecrt_master_activate (SDO window is open).
// Returns true if the fault cleared within the timeout, false on timeout.
//
// WHY THIS IS NEEDED:
//
//	The faultReset YAML sequence sends CW=0x0080 to clear a latched CiA-402
//	fault. The drive needs time to process this and exit the Fault PDS state.
//	Calling FastPowerOff (CW=0x0006) before fault bit clears sends the Shutdown
//	command into a transitional PDS state, which can prevent the drive from
//	reaching "Ready To Switch On" cleanly before ecrt_master_activate is called.
func waitForFaultClearSDO(dev *MasterDevice, timeout time.Duration) bool {
	operation, err := GetEtherCATOperation("readStatusword", dev.Device.AddressConfigName)
	if err != nil {
		// Config doesn't have readStatusword yet — fall back to a fixed sleep
		// long enough to cover the worst-case A6 Minas fault-exit time (~600ms).
		logger.Warn("[SETUP] waitForFaultClearSDO: no readStatusword operation configured for",
			dev.Device.AddressConfigName, "— using 600ms fallback sleep")
		time.Sleep(600 * time.Millisecond)
		return true // non-fatal: proceed, we just can't confirm
	}
	step := operation.Steps[0]
	deadline := time.Now().Add(timeout)
	for time.Now().Before(deadline) {
		sw, sdoErr := SDOUpload2(dev.Master, dev.Position, step)
		if sdoErr == nil && (uint16(sw)&0x0008) == 0 {
			logger.Info(fmt.Sprintf("[SETUP] Fault bit cleared — sw=0x%04X device:%s",
				uint16(sw), dev.Name))
			return true
		}
		time.Sleep(20 * time.Millisecond)
	}
	sw, _ := SDOUpload2(dev.Master, dev.Position, step)
	logger.Warn(fmt.Sprintf("[SETUP] waitForFaultClearSDO: timeout after %v — "+
		"fault bit still set sw=0x%04X device:%s", timeout, uint16(sw), dev.Name))
	return false
}

// waitForReadyToSwitchOnSDO polls 0x6041 (statusword) via SDO until the drive
// reaches CiA-402 PDS "Ready To Switch On" (sw & 0x6F == 0x21) or
// "Switch On Disabled" (sw & 0x6F == 0x40), or the deadline expires.
//
// Must only be called before ecrt_master_activate (SDO window is open).
// Returns true if the drive confirmed a safe state within the timeout.
//
// WHY THIS IS NEEDED:
//
//	FastPowerOff sends CW=0x0006 (Shutdown command) via SDO, but the old code
//	only slept a fixed 500ms before calling ecrt_master_activate. If the A6
//	Minas hasn't finished the Shutdown PDS transition when the ESM walks
//	PREOP→SAFEOP→OP, the drive raises Error 80 ("ESM unauthorized request").
//	Actively polling 0x6041 until PDS=0x21 eliminates this race entirely.
func waitForReadyToSwitchOnSDO(dev *MasterDevice, timeout time.Duration) bool {
	operation, err := GetEtherCATOperation("readStatusword", dev.Device.AddressConfigName)
	if err != nil {
		// Config doesn't have readStatusword yet — fall back to the old fixed sleep.
		logger.Warn("[SETUP] waitForReadyToSwitchOnSDO: no readStatusword operation configured for",
			dev.Device.AddressConfigName, "— using 500ms fallback sleep")
		time.Sleep(500 * time.Millisecond)
		return true // non-fatal: proceed without confirmation
	}
	step := operation.Steps[0]
	deadline := time.Now().Add(timeout)
	for time.Now().Before(deadline) {
		sw, sdoErr := SDOUpload2(dev.Master, dev.Position, step)
		if sdoErr == nil {
			state := uint16(sw) & 0x006F
			// 0x0021 = Ready To Switch On  (Shutdown command accepted — safe for ESM)
			// 0x0040 = Switch On Disabled   (also safe for ESM transitions)
			if state == 0x0021 || state == 0x0040 {
				logger.Info(fmt.Sprintf("[SETUP] Drive confirmed safe PDS state before activation "+
					"— sw=0x%04X device:%s", uint16(sw), dev.Name))
				return true
			}
		}
		time.Sleep(20 * time.Millisecond)
	}
	sw, _ := SDOUpload2(dev.Master, dev.Position, step)
	logger.Warn(fmt.Sprintf("[SETUP] waitForReadyToSwitchOnSDO: timeout after %v — "+
		"drive did not confirm safe state sw=0x%04X device:%s", timeout, uint16(sw), dev.Name))
	return false
}

// initListeners starts all background goroutines.
// pdoOK tells it whether the PDO cyclic task is running.
func initListeners(devices []*MasterDevice, pdoOK bool) {
	if len(devices) == 0 {
		return
	}

	initDriverActionListener()
	initDriverStatusKeeperListener()
	listenSystemReset()

	// pollDrivePosition is the unified position poller.
	// Internally it checks device.PdoReady to decide whether to read from the
	// PDO memory buffer or fall back to SDO — and it always notifies the UI.
	pollDrivePosition(devices)
	// Only poll errors via SDO when PDO is not running.
	pollDriveError(masterDevices)
	pollIOStat(masterDevices)
	// ── BPF: start Modbus poller after all listeners are ready ──
	StartBPFPoller()
}

// ShutdownMasters safely stops all drives and the PDO cyclic task.
//
// Three-phase shutdown — prevents Error 80 ("ESM unauthorized request error
// protection" raised when ecrt_release_master walks ESM OP→SAFEOP while the
// drive PDS is still at Operation Enabled):
//
//	Phase 1 — Arm pdoShutdownActive on every device.
//	  The cyclic standby branch writes CW=0x0006 (Shutdown) instead of
//	  CW=0x000F on every 1ms tick, walking PDS down automatically.
//
//	Phase 2 — Poll statusword until PDS is safe (sw&0x6F == 0x0021 or 0x0040).
//	  Deadline extended to 3 seconds. If the drive reaches a safe state or is
//	  already faulted (bit3=1) we proceed to Phase 3 immediately.
//
//	Phase 2b — Hard block if drive is still at Operation Enabled after Phase 2.
//	  ROOT CAUSE FIX: the old code logged a Warn and called StopPDOCyclic()
//	  immediately when Phase 2 timed out. That is what caused Error 80 to latch
//	  on every stop/exit — ecrt_release_master fired with PDS=Op Enabled.
//	  Now we log a hard Error and let StopPDOCyclic's internal session stop handler
//	  (which sends CW=0x0006 in a tight 1ms C loop for up to 2s) finish the job
//	  before ecrt_release_master is called.
//
//	Phase 3 — StopPDOCyclic.
//	  By the time we reach here the drive has either reached a safe PDS state,
//	  or the session stop handler has made its best effort. The IgH watchdog
//	  OP→SAFEOP now fires onto a drive that is at "Ready To Switch On", so no
//	  Error 80 is raised.
//
// NOTE: PDOFaultReset is NOT called here. It would walk the drive BACK to
// Operation Enabled which is exactly the wrong state to be in before shutdown.
func ShutdownMasters() {
	pdoCyclicMu.Lock()
	defer pdoCyclicMu.Unlock()
	shutdownMastersLocked()
}

func shutdownMastersLocked() {
	run := pdoLifecycle.run
	if run == nil {
		return
	}
	devices := run.devices

	logger.Info("[SHUTDOWN] Starting 3-phase graceful shutdown to prevent Error 80")

	// Phase 1: Halt motion + arm shutdown flag on all devices.
	for _, dev := range devices {
		dev.EnableJogPDO(false)
		dev.EnablePosPDO(false)
		dev.desiredTargetVelocity.Store(0)
		dev.pdoShutdownActive.Store(true) // Forces cyclic loop to send CW=0x0006
	}
	logger.Info("[SHUTDOWN] pdoShutdownActive=true — cyclic now sends CW=0x0006 every tick")

	// Phase 2: Wait for ALL drives to reach a safe idle state.
	// Extended from 2s to 3s — the A6 Minas occasionally needs more than 2s to
	// walk from Operation Enabled to Ready To Switch On when under load.
	//
	// FIX: Previously only checked masterDevices[0]. On a 2-axis system, Axis B
	// could still be at Operation Enabled when Phase 3 fired, causing Error 80.
	// Now polls ALL devices and only proceeds once every drive is in a safe state.
	deadline := time.Now().Add(3 * time.Second)
	for time.Now().Before(deadline) {
		allSafe := true
		for _, dev := range devices {
			sw := uint16(dev.PDOStatus.Load() & 0xFFFF)
			state := sw & 0x006F
			// 0x0021 = Ready To Switch On  (target — safe for ESM transitions)
			// 0x0040 = Switch On Disabled  (also safe)
			// bit3   = Drive already faulted (ESM will drop regardless)
			if !(state == 0x0021 || state == 0x0040 || (sw&0x0008) != 0) {
				allSafe = false
				break
			}
		}
		if allSafe {
			logger.Info("[SHUTDOWN] All drives at safe PDS state — proceeding to StopPDOCyclic")
			break
		}
		time.Sleep(10 * time.Millisecond)
	}

	// Phase 2b: ROOT CAUSE FIX for Error 80.
	//
	// Check if ANY drive is STILL at Operation Enabled after Phase 2.
	// If so, log a hard Error — this is an abnormal condition.
	// The session stop handler inside the cyclic goroutine will keep sending
	// CW=0x0006 in a tight 1ms C loop for up to 2 more seconds after receiving
	// the stop signal, giving each drive another window to reach Ready To Switch On.
	//
	// FIX: Previously only checked masterDevices[0] — now checks all devices.
	for _, dev := range devices {
		finalSW := uint16(dev.PDOStatus.Load() & 0xFFFF)
		if finalSW&0x006F == 0x0027 {
			logger.Error(fmt.Sprintf(
				"[SHUTDOWN] Drive %s still at Operation Enabled (sw=0x%04X) after 3s. "+
					"session stop handler will attempt a final 2s CW=0x0006 burst before "+
					"releasing master. If Error 80 occurs, inspect hardware preventing servo-off.",
				dev.Name, finalSW))
		}
	}

	// Phase 3: Stop cyclic + release master (ecrt_release_master called inside).
	// StopPDOCyclic signals the session stop channel. The cyclic goroutine will:
	//   1. Send CW=0x0006 every 1ms for up to 2 seconds (extended from 500ms fix).
	//   2. Only exit once PDS reaches Ready To Switch On or deadline expires.
	//   3. Close the session done channel, then ecrt_release_master is called below.
	stopPDOCyclicLocked()
}

// PowerOnMasters powers on all available masters.
func PowerOnMasters() {
	for _, device := range masterDevices {
		PowerOn(device)
	}
}

// GetEtherCATOperation returns the operation configured in ethercat-device-addressing.yml.
func GetEtherCATOperation(operation string, deviceAddressConfigName string) (ethercatDevice.Operation, error) {
	addressMapping := getEtherCATAddress(deviceAddressConfigName)
	return addressMapping.GetOperation(operation)
}

// HasDriverConnected returns true when all drivers connected successfully.
func HasDriverConnected() bool {
	driverConnectionMu.RLock()
	defer driverConnectionMu.RUnlock()
	return driverConnectionStatus == "SUCCESS"
}

func getMasterDevices() []*MasterDevice {
	return masterDevices
}

func getEtherCATAddress(deviceAddressConfigName string) ethercatDevice.Ethercat {
	return ethercatAddressMapping[deviceAddressConfigName]
}
