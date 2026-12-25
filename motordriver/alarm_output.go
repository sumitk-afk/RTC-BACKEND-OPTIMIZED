package motordriver

import (
	"fmt"
	"sync"
	"time"

	channels "EtherCAT/channels"
	logger "EtherCAT/logger"
)

// Alarm output to the CNC (ALM_OUT).
//
// Before this change, the "ALM OUT" lamp on the HMI was only the drive fault
// bit (statusword bit 3) and the physical ALM wire to the CNC was switched by
// the drive firmware itself, so it only reacted to drive faults. Alarms raised
// by the software (clamp/declamp failure, RS232, ECS, limits, emergency ...)
// never reached the CNC.
//
// When device-configuration.yml sets alarm-output-mask, the software drives
// that 0x60FE output from:  drive fault  OR  any alarm shown on the HMI.
// It is enforced as a level on every I/O poll, not only on change, because
// other code (fault reset) rewrites the whole output word and would otherwise
// silently drop the bit.

// alarmOutputLast remembers the last logged state per drive so transitions
// are logged once instead of every poll cycle.
var alarmOutputLast sync.Map // drive name -> bool

// alarmConditionActive is true when the drive reports a fault or the HMI is
// showing any alarm.
func alarmConditionActive(dev *MasterDevice) bool {
	driveFault := (uint16(dev.PDOStatus.Load()&0xFFFF) & 0x0008) != 0
	return driveFault || channels.HMIAlarmActive()
}

// alarmOutputConfigured reports whether this device drives the CNC alarm output.
func alarmOutputConfigured(dev *MasterDevice) bool {
	return dev != nil && dev.Device.AlarmOutputMask != 0
}

// updateAlarmOutput drives the configured alarm output and returns the value
// to show as ALM OUT on the HMI. When no output is configured it changes
// nothing and returns driveFaultLamp unchanged (previous behaviour).
func updateAlarmOutput(dev *MasterDevice, driveFaultLamp bool) bool {
	external := externalAlarmEnabled()
	if !alarmOutputConfigured(dev) && !external {
		return driveFaultLamp
	}
	alarm := alarmConditionActive(dev)
	if external {
		noteExternalAlarm(dev.Name, alarm)
	}
	if alarmOutputConfigured(dev) {
		applyAlarmOutputBits(dev, alarm)
	}
	return alarm
}

// ---------------------------------------------------------------------------
// External FIN / ALM outputs (Raspberry Pi GPIO)
//
// Optional second path for the two CNC signals, independent of the drive's
// output transistors and of its brake logic. main.go installs the functions
// when envconfig.yaml has gpio_outputs_enabled: true; until then (and when
// disabled) nothing here does anything. The drive outputs keep working
// unchanged, so switching back is only a setting.
// ---------------------------------------------------------------------------

var (
	extOutMu     sync.Mutex
	extFinOutput func(on bool)    // FIN pulse on/off
	extAlmOutput func(alarm bool) // true = an alarm is active
	extAlmPerDev = map[string]bool{}
	extAlmSent   bool
	extAlmKnown  bool
)

// DriveAlarmOnWhenHealthy returns the drive ALM output polarity
// (alarm-output-on-when-healthy in device-configuration.yml) of the first
// drive that has an ALM output configured; ok=false if none has one. Used so
// the GPIO ALM relay can switch exactly like the drive's ALM ("set brake").
func DriveAlarmOnWhenHealthy() (onWhenHealthy bool, ok bool) {
	for _, dev := range getMasterDevices() {
		if alarmOutputConfigured(dev) {
			return dev.Device.AlarmOutputOnWhenHealthy, true
		}
	}
	return false, false
}

// SetExternalOutputs installs the GPIO output functions (nil = not used).
func SetExternalOutputs(fin func(on bool), alarm func(alarm bool)) {
	extOutMu.Lock()
	defer extOutMu.Unlock()
	extFinOutput = fin
	extAlmOutput = alarm
	extAlmPerDev = map[string]bool{}
	extAlmKnown = false
}

func externalAlarmEnabled() bool {
	extOutMu.Lock()
	defer extOutMu.Unlock()
	return extAlmOutput != nil
}

// setExternalFin switches the external FIN output; it reports whether an
// external FIN output is installed.
func setExternalFin(on bool) bool {
	extOutMu.Lock()
	f := extFinOutput
	extOutMu.Unlock()
	if f == nil {
		return false
	}
	f(on)
	return true
}

// noteExternalAlarm records one drive's alarm state and drives the external
// ALM output with "any drive in alarm". It writes the pin only on a change,
// although the I/O loop calls it every cycle.
func noteExternalAlarm(drive string, alarm bool) {
	extOutMu.Lock()
	extAlmPerDev[drive] = alarm
	any := false
	for _, a := range extAlmPerDev {
		any = any || a
	}
	f := extAlmOutput
	changed := !extAlmKnown || any != extAlmSent
	extAlmSent, extAlmKnown = any, true
	extOutMu.Unlock()
	if f != nil && changed {
		logger.Info(fmt.Sprintf("[ALM-OUT-GPIO] alarm=%t hmi=%q", any, channels.HMIAlarmText()))
		f(any)
	}
}

// applyAlarmOutputBits writes the alarm output for the given alarm state.
func applyAlarmOutputBits(dev *MasterDevice, alarm bool) {
	mask := dev.Device.AlarmOutputMask
	if !dev.PdoDigOutReady || !IsPDOActive() {
		return
	}

	// A fault reset deliberately narrows the output mask to the brake bit for
	// a short settle window. Do not fight it; re-assert once the full mask is back.
	if dev.desiredDigOutMask.Load()&mask != mask {
		return
	}

	wantOn := alarm
	if dev.Device.AlarmOutputOnWhenHealthy {
		wantOn = !alarm
	}

	if prev, ok := alarmOutputLast.Load(dev.Name); !ok || prev.(bool) != alarm {
		alarmOutputLast.Store(dev.Name, alarm)
		logger.Info(fmt.Sprintf("[ALM-OUT] drive=%s alarm=%t output=%t mask=0x%08X hmi=%q",
			dev.Name, alarm, wantOn, mask, channels.HMIAlarmText()))
	}

	cur := dev.desiredDigOutVal.Load() & mask
	if (wantOn && cur == mask) || (!wantOn && cur == 0) {
		return // already correct — avoid a log line per poll cycle
	}
	PDOUpdateDigitalOutputBits(dev, mask, wantOn)
}

// ---------------------------------------------------------------------------
// External UNCLAMP output (Raspberry Pi GPIO)
//
// Replaces the drive's BRK-OFF output (SO1), which switched the unclamp
// solenoid in hardware: ON while the servo is enabled, OFF at servo off.
// The relay is ON (table unclamped) only while ALL of these hold:
//   - EtherCAT is running and the drive's process data is current,
//   - the drive is in Operation Enabled (servo ON) without a fault,
//   - the clamp sequence has not commanded clamp (breakBit, the software
//     clamp state set by breakOn / cleared by breakOff),
//   - no emergency is latched.
// Anything else -> OFF -> clamped. It runs in its own loop (not the I/O
// listener, which Reset stops for a moment), so it never holds a stale state.
// A stopped program or Pi drops the relay, i.e. the table clamps.
// ---------------------------------------------------------------------------

const unclampEvalPeriod = 5 * time.Millisecond

var (
	extUnclampMu     sync.Mutex
	extUnclampOutput func(on bool)
	extUnclampStop   chan struct{}
)

// SetExternalUnclamp installs (f != nil) or removes (f == nil) the GPIO
// UNCLAMP output and starts/stops its evaluation loop.
func SetExternalUnclamp(f func(on bool)) {
	extUnclampMu.Lock()
	defer extUnclampMu.Unlock()
	if extUnclampStop != nil {
		close(extUnclampStop)
		extUnclampStop = nil
	}
	extUnclampOutput = f
	if f == nil {
		return
	}
	stop := make(chan struct{})
	extUnclampStop = stop
	go unclampLoop(f, stop)
}

func unclampLoop(f func(on bool), stop chan struct{}) {
	t := time.NewTicker(unclampEvalPeriod)
	defer t.Stop()
	known, last := false, false
	for {
		want, why := unclampWanted(getMasterDevices())
		if !known || want != last {
			known, last = true, want
			logger.Info(fmt.Sprintf("[UNCLAMP-GPIO] unclamp=%t (%s)", want, why))
			f(want)
		}
		select {
		case <-stop:
			return
		case <-t.C:
		}
	}
}

// unclampWanted decides the UNCLAMP relay; why explains the decision for the log.
func unclampWanted(devs []*MasterDevice) (bool, string) {
	if !IsPDOActive() {
		return false, "EtherCAT not running"
	}
	if channels.EmergencyActive() {
		return false, "emergency latched"
	}
	n := 0
	for _, dev := range devs {
		if dev == nil {
			continue
		}
		n++
		if !dev.pdoInputsValid.Load() {
			return false, dev.Name + ": drive data not current"
		}
		sw := uint16(dev.PDOStatus.Load() & 0xFFFF)
		if sw&0x0008 != 0 {
			return false, dev.Name + ": drive fault"
		}
		if sw&0x006F != 0x0027 {
			return false, dev.Name + ": servo off"
		}
		if dev.desiredDigOutVal.Load()&breakBit != 0 {
			return false, dev.Name + ": clamp commanded"
		}
	}
	if n == 0 {
		return false, "no drive"
	}
	return true, "servo on, declamp commanded"
}
