package motordriver

//Listen for any action request on Motor to perform from the client. For e.g. reset, zero reference, etc

import (
	"EtherCAT/rotaryabs"
	dt "EtherCAT/datatypes"
	channels "EtherCAT/channels"
	logger "EtherCAT/logger"
	"EtherCAT/motordriver/statusnotifier"
	"EtherCAT/settings"
	"fmt"
	"math"
	"strconv"
	"sync"
	"sync/atomic"
	"time"
)

// isActionListening is true while the listenDriverAction goroutine is running.
var isActionListening atomic.Bool

// rotation_direction is a package-level variable used to store the last jog direction.
var rotation_direction int

func initDriverActionListener() {
	logger.Debug("starting driver action listener")
	channels.DriverActionChannel = make(chan channels.DriverAction, 100)
	channels.DriveActionChannelReady()
	isActionListening.Store(false)
	go listenDriverAction()
	deadline := time.Now().Add(1 * time.Second)
	for !isActionListening.Load() && time.Now().Before(deadline) {
		time.Sleep(1 * time.Millisecond)
	}
}

func stopDriverActionListener() {
	// Bounded: if the action queue is full, a blocking send here stopped the
	// whole Reset before reset_done (HMI locked until restart).
	ch := channels.DriverActionChannel
	if ch == nil {
		return
	}
	msg := channels.DriverAction{Action: channels.EXIT_DRIVE_LISTENER}
	select {
	case ch <- msg:
	case <-time.After(1 * time.Second):
		logger.Warn("[RESET] action queue full - EXIT not queued, continuing")
	}
}

func getDeviceForAction(msg channels.DriverAction) *MasterDevice {
	devices := getMasterDevices()
	if len(devices) == 0 {
		return nil
	}
	if msg.DriveName != "" {
		for _, d := range devices {
			if d.Name == msg.DriveName {
				return d
			}
		}
		logger.Warn("[ACTION] device not found for DriveName:", msg.DriveName,
			"— falling back to devices[0]")
	}
	return devices[0]
}

func listenDriverAction() {
	isActionListening.Store(true)
	for {
		msg := <-channels.DriverActionChannel
		actionBusy.Store(true)
		handleDriverAction(msg)
		actionBusy.Store(false)
		if msg.Action == channels.EXIT_DRIVE_LISTENER {
			return
		}
	}
}

// handleDriverAction runs one queued command. EXIT_DRIVE_LISTENER is handled
// by the caller after this returns.
func handleDriverAction(msg channels.DriverAction) {
	if msg.HasResetStamp && msg.ResetStamp != channels.ResetStamp() {
		logger.Warn("[RESET] discarded pre-reset action ", msg.Action)
		return
	}
	if msg.ProgramRunID != 0 && !dt.ExecController.IsCurrent(msg.ProgramRunID) {
		logger.Warn("[EXECUTOR] discarded stale program action ", msg.Action)
		return
	}
	// Recovery commands and listener shutdown remain available. No queued
	// program or manual motion may be launched while Reset owns the system.
	if channels.ResetActive() {
		switch msg.Action {
		case channels.EXIT_DRIVE_LISTENER, channels.EMERGENCY, channels.STOP_JOG, channels.FAST_POWER_OFF:
		default:
			logger.Warn("[RESET] discarded action ", msg.Action)
			return
		}
	}
	{
		switch msg.Action {
		case channels.RESET:
			performSysReset(true)

		case channels.MANUAL_JOG:
			device := getDeviceForAction(msg)
			if device == nil {
				logger.Error("[MANUAL_JOG] no device available")
				return
			}
			rotation_direction = msg.Direction
			var err error
			if msg.Value == "" {
				// Legacy clients keep using Machine Parameters > Jog Feed.
				err = ManualJog(device, msg.Direction)
			} else {
				jogFeed, parseErr := strconv.ParseFloat(msg.Value, 64)
				if parseErr != nil || !dt.ValidJogFeed(jogFeed) {
					logger.Error("[MANUAL_JOG] invalid frontend Jog Feed:", msg.Value)
					statusnotifier.Alarm("Invalid Manual Jog Feed")
					return
				}
				err = ManualJog(device, msg.Direction, jogFeed)
			}
			if err != nil {
				logger.Error("[MANUAL_JOG] failed:", err)
				statusnotifier.Alarm(err.Error())
			}

		case channels.STOP_JOG:
			device := getDeviceForAction(msg)
			if device == nil {
				return
			}
			StopJog(device)

		case channels.ZERO_REF:
			device := getDeviceForAction(msg)
			if device == nil {
				return
			}
			go startZeroReference(device)

		case channels.STEP_MODE_ENABLE:
			logger.Debug("step mode enabled - configureDriver bypassed")

		case channels.STEP_MODE:
			device := getDeviceForAction(msg)
			if device == nil {
				channels.StepModeComplete() // never leave the step button locked
				return
			}
			pos, err := strconv.ParseFloat(msg.Value, 64)
			if err != nil || math.IsNaN(pos) || math.IsInf(pos, 0) {
				statusnotifier.Alarm("Invalid step position")
				channels.StepModeComplete()
				return
			}
			// Step mode is incremental. Its direction comes from the requested
			// physical direction, and is committed only after the PP move succeeds.
			if msg.Direction < 0 {
				pos = -math.Abs(pos)
			} else if msg.Direction > 0 {
				pos = math.Abs(pos)
			}
			if err := stepMode(device, pos); err != nil {
				logger.Error("[STEP] ", err)
				statusnotifier.Alarm(err.Error())
			}

		case channels.SET_RPM:
			handleProgramFeed(msg)

		case channels.MOVE_TO_POSITION:
			device := getDeviceForAction(msg)
			if device == nil {
				return
			}
			degree, _ := strconv.ParseFloat(msg.Value, 64)
			stamp := channels.ResetStamp()
			emergencySeq := channels.EmergencySeq()
			go func() {
				if err := moveMotorToDegreeScoped(device, degree, stamp, emergencySeq, msg.ProgramRunID); err != nil {
					// Ignore completions from a pre-reset goroutine.
					if channels.ResetStamp() != stamp || channels.EmergencySeq() != emergencySeq ||
						(msg.ProgramRunID != 0 && !dt.ExecController.IsCurrent(msg.ProgramRunID)) {
						return
					}
					logger.Error("[MOVE] ", err)
					dt.ExecController.Cancel()
					statusnotifier.Alarm(err.Error())
					channels.NotifyCmdComplete()
					channels.ReleaseSingleModeWait()
				}
			}()

		case channels.START_EXECUTION:
			device := getDeviceForAction(msg)
			if device == nil {
				return
			}
			logger.Trace("program exec started")
			notifyDriverStatus("reset", "", device)

		case channels.POSITION_MODE:
			device := getDeviceForAction(msg)
			if device == nil {
				return
			}
			notifyDriverStatus("mode", msg.Value, device)

		case channels.SHORTEST_PATH_ENABLED:
			device := getDeviceForAction(msg)
			if device == nil {
				return
			}
			notifyDriverStatus("shortest_path_enable", msg.Value, device)

		case channels.EMERGENCY:
			// Legacy queued path. The HMI and CMM now call EmergencyNow directly.
			channels.TriggerEmergency()
			device := getDeviceForAction(msg)
			if device == nil {
				return
			}
			// Never wait behind a running (possibly stuck) emergency: that
			// blocked this listener, so no later command ever ran.
			if !emergencyMu.TryLock() {
				logger.Warn("[PRIORITY] EMERGENCY already being handled")
				statusnotifier.SocketMessage("emergency_done", "emergency already active")
				return
			}
			runEmergency(device)
			emergencyMu.Unlock()

		case channels.PROGRAM_EXEC_COMPLETED:
			device := getDeviceForAction(msg)
			if device == nil {
				return
			}
			logger.Trace("program exec completed")
			notifyDriverStatus("reset", "", device)

		case channels.FAST_POWER_OFF:
			device := getDeviceForAction(msg)
			if device == nil {
				return
			}
			FastPowerOff(device)

		case channels.RESET_MULTI_TURN:
			device := getDeviceForAction(msg)
			if device == nil {
				statusnotifier.Alarm("Multiturn reset failed: selected drive not found")
				return
			}
			if device.Driver == nil {
				statusnotifier.Alarm("Multiturn reset is not supported for drive: " + device.Name)
				return
			}

			// Operator feedback on the Machine Parameters screen: started now,
			// then multiturn_reset_success / multiturn_reset_failed below.
			statusnotifier.SocketMessage("multiturn_reset_started",
				"Multiturn reset started for drive "+device.Name+" - servo OFF, please wait...")

			// Snapshot Error 40 before the encoder-clear sequence. After a
			// successful clear the PDO error becomes zero, so checking afterward
			// cannot distinguish recovery from a normal coordinate-zero reset.
			wasError40 := normalizeErrorCode(int(device.PDOErr.Load()&0xFFFF)) == 40

			// Reset only the selected drive. Resetting all axes would redefine
			// unrelated encoder origins.
			if err := resetMultiTurn([]*MasterDevice{device}); err != nil {
				message := "Multiturn reset failed for drive " + device.Name + ": " + err.Error()
				logger.Error("[RESET_MULTI_TURN] ", message)
				statusnotifier.Alarm(message)
				statusnotifier.SocketMessage("multiturn_reset_failed", message)
				return
			}

			encoderOrigin, machineHome, err := captureAndSaveHomingCalibration(device)
			if err != nil {
				message := "Multiturn reset completed, but home calibration failed for drive " +
					device.Name + ": " + err.Error()
				logger.Error("[RESET_MULTI_TURN] ", message)
				statusnotifier.Alarm(message)
				statusnotifier.SocketMessage("multiturn_reset_failed", message)
				return
			}
			logger.Info("[RESET_MULTI_TURN] home calibration saved: drive=", device.Name,
				" encoderOrigin=", encoderOrigin, " machineHome=", machineHome)

			if wasError40 {
				message := "Multiturn reset successful. Error 40 cleared and drive restored. Home reference updated; run Zero Reference."
				logger.Info("[RESET_MULTI_TURN] ", message)
				statusnotifier.AlarmCleared()
				statusnotifier.SocketMessage("multiturn_reset_success", message)
				return
			}

			message := "Multiturn reset successful. Home reference updated from Home Offset; run Zero Reference."
			logger.Info("[RESET_MULTI_TURN] ", message)
			statusnotifier.SocketMessage("multiturn_reset_success", message)

		case channels.SET_WORK_OFFSET:
			device := getDeviceForAction(msg)
			if device == nil {
				return
			}
			notifyDriverStatusWithWait("workoffset", msg.Value, device)

		case channels.SETTINGS_CHANGED:
			applyClampIfSettingsChanged()
			recalculateCalibratedHomes()

		case channels.STOP_PROGRAM_EXECUTION:
			device := getDeviceForAction(msg)
			if device == nil {
				return
			}
			stopECSCheck()
			if IsPDOActive() && device.PdoReady {
				if device.IsJogEnabled() {
					_ = StopJog(device)
					_ = device.SetTargetVelocityPDO(0)
					logger.Info("[PDO] STOP_PROGRAM_EXECUTION: jog stopped immediately")
				}
				if device.IsPosEnabled() {
					logger.Info("[PDO] STOP_PROGRAM_EXECUTION: position move allowed to complete before stopping")
				}
			}

		case channels.EXIT_DRIVE_LISTENER:
			logger.Debug("stopping driver action listener")
			isActionListening.Store(false)
			return

		default:
			logger.Error("listenDriverAction->unrecognized driver action type passed", msg.Action)
		}
	}
}

// captureStableEncoderPosition waits until the PDO encoder value is no longer
// changing. A multiturn reset can complete at the SDO level one or more PDO
// cycles before the new absolute value is visible to the application.
func captureStableEncoderPosition(device *MasterDevice) (int32, error) {
	if device == nil || !device.PdoReady {
		return 0, fmt.Errorf("PDO position is not ready")
	}
	const (
		stableSamples = 5
		stableDrift   = int64(1)
	)
	// Do not accept the still-stable pre-reset PDO value. Give the drive and
	// EtherCAT domain time to publish several frames with the new origin first.
	time.Sleep(300 * time.Millisecond)
	deadline := time.Now().Add(3 * time.Second)
	// In absolute mode 4 compare the continuous logical position: a raw value
	// jittering across the 0 / modulo seam would otherwise never look stable.
	modulo := device.AbsCfg.Modulo()
	previous := device.positionForMath()
	stable := 0
	for time.Now().Before(deadline) {
		time.Sleep(20 * time.Millisecond)
		current := device.positionForMath()
		drift := rotaryabs.Abs64(current - previous)
		if drift <= stableDrift {
			stable++
			if stable >= stableSamples {
				if modulo > 0 {
					// Store the origin inside the drive's absolute window
					// [0, modulo). It fits int32 (modulo is validated) and is
					// congruent with both the raw and logical position.
					return int32(rotaryabs.Mod(current, modulo)), nil
				}
				return int32(current), nil
			}
		} else {
			stable = 0
		}
		previous = current
	}
	return 0, fmt.Errorf("encoder position did not settle after multiturn reset")
}

func homingAposFromOffset(device *MasterDevice, encoderOrigin int32) (int32, error) {
	if device == nil || device.Device.DriveXRatio <= 0 {
		return 0, fmt.Errorf("invalid drive_x_ratio")
	}
	ds := settings.GetDriverSettings(device.Name)
	offsetPulses := int64(math.Round(float64(ds.HomingOffset) * float64(device.Device.DriveXRatio)))
	home := int64(encoderOrigin) + offsetPulses
	if m := device.AbsCfg.Modulo(); m > 0 {
		// Absolute mode 4: keep the home count inside [0, modulo).
		home = rotaryabs.Mod(home, m)
	}
	if home < int64(-1<<31) || home > int64(1<<31-1) {
		return 0, fmt.Errorf("home pulse target overflow: origin=%d offset=%d", encoderOrigin, offsetPulses)
	}
	return int32(home), nil
}

func captureAndSaveHomingCalibration(device *MasterDevice) (int32, int32, error) {
	if device != nil && device.moduloMode() {
		if msg := device.AbsSetupError(); msg != "" {
			// Never stamp a calibration as "captured in Pr0.15 = 4" when the
			// drive was not verified to be in that setup.
			return 0, 0, fmt.Errorf("absolute encoder setup not verified, home not saved: %s", msg)
		}
	}
	encoderOrigin, err := captureStableEncoderPosition(device)
	if err != nil {
		return 0, 0, err
	}
	machineHome, err := homingAposFromOffset(device, encoderOrigin)
	if err != nil {
		return 0, 0, err
	}
	// Record the absolute frame ("" for linear axes) so a calibration from a
	// different Pr0.15 setup is never silently reused.
	if err := settings.SaveHomingCalibrationInFrame(device.Name, encoderOrigin, machineHome,
		device.Device.DriveXRatio, device.AbsCfg.Frame()); err != nil {
		return 0, 0, err
	}
	device.AposCorrection.Store(0)
	return encoderOrigin, machineHome, nil
}

// recalculateCalibratedHomes applies a newly edited Home Offset to the encoder
// origin captured by the last multiturn reset. It never reads the current
// table position, so changing settings cannot make the reference drift.
func recalculateCalibratedHomes() {
	for _, device := range getMasterDevices() {
		ds := settings.GetDriverSettings(device.Name)
		if !homeCalibrationValid(device, ds) {
			continue
		}
		machineHome, err := homingAposFromOffset(device, ds.EncoderZeroApos)
		if err != nil {
			logger.Error("[HOME-CAL] cannot apply Home Offset for ", device.Name, ": ", err)
			continue
		}
		if machineHome == ds.HomingApos && ds.HomingDriveXRatio == device.Device.DriveXRatio {
			continue
		}
		if err := settings.SaveHomingCalibration(device.Name, ds.EncoderZeroApos, machineHome, device.Device.DriveXRatio); err != nil {
			logger.Error("[HOME-CAL] cannot save recalculated home for ", device.Name, ": ", err)
			continue
		}
		logger.Info("[HOME-CAL] Home Offset applied: drive=", device.Name,
			" encoderOrigin=", ds.EncoderZeroApos, " oldHome=", ds.HomingApos,
			" newHome=", machineHome, " oldRatio=", ds.HomingDriveXRatio,
			" newRatio=", device.Device.DriveXRatio)
	}
}

func doneDriverAction() {
	channels.NotifyCmdComplete()
}

// drainActionQueue discards every command still waiting in the action queue.
func drainActionQueue() int {
	ch := channels.DriverActionChannel
	if ch == nil {
		return 0
	}
	n := 0
	for {
		select {
		case msg := <-ch:
			if msg.Action == channels.EXIT_DRIVE_LISTENER {
				// Not ours to drop: put it back for the listener.
				select {
				case ch <- msg:
				default:
				}
				return n
			}
			n++
		default:
			return n
		}
	}
}

// actionBusy is true while the action listener is executing a command.
var actionBusy atomic.Bool

func waitActionIdle(timeout time.Duration) {
	deadline := time.Now().Add(timeout)
	for actionBusy.Load() && time.Now().Before(deadline) {
		time.Sleep(5 * time.Millisecond)
	}
}

var emergencyMu sync.Mutex

// EmergencyNow handles an emergency request immediately (HMI / CMM).
func EmergencyNow(driveName string) {
	channels.TriggerEmergency() // cyclic task: Quick Stop from the next 1 ms cycle
	abortSequences("EMERGENCY")
	go func() {
		// The HMI keeps Reset disabled until emergency_done arrives, so
		// every press must end with it - even if a step hangs.
		if !emergencyMu.TryLock() {
			// Emergency is already latched above; the earlier one is still
			// stopping. Answer this press instead of waiting behind it.
			logger.Warn("[PRIORITY] EMERGENCY already being handled")
			statusnotifier.SocketMessage("emergency_done", "emergency already active")
			return
		}
		defer emergencyMu.Unlock()
		finished := make(chan struct{})
		defer close(finished)
		go func() {
			select {
			case <-finished:
			case <-time.After(emergencyReplyTimeout):
				logger.Error("[PRIORITY] EMERGENCY handling not finished after ", emergencyReplyTimeout, " - releasing HMI")
				statusnotifier.SocketMessage("emergency_done", "emergency completed")
			}
		}()
		device := getDeviceForAction(channels.DriverAction{DriveName: driveName})
		if device == nil {
			logger.Error("[PRIORITY] EMERGENCY: no device available")
			statusnotifier.SocketMessage("emergency_done", "emergency completed")
			statusnotifier.Alarm("Software Emergency pressed")
			return
		}
		runEmergency(device)
	}()
}

// Normal emergency: well under 1 s. Before PDO runs, SDO retries can take
// several seconds, so 30 s only fires on a real hang.
const emergencyReplyTimeout = 30 * time.Second

// runEmergency is the emergency handling shared by EmergencyNow and the
// (legacy) queued EMERGENCY action.
func runEmergency(device *MasterDevice) {
	channels.WriteCommandExecInput("reset", "")
	stopECSCheck()
	emergency(device)
	PowerOffAll(getMasterDevices())
	statusnotifier.SocketMessage("emergency_done", "emergency completed")
	statusnotifier.Alarm("Software Emergency pressed")
}

// handleProgramFeed keeps SDO acknowledgements separate from manual/zero-ref
// operations. A failure must retire this program before any next move can run.
func handleProgramFeed(msg channels.DriverAction) {
	stamp, emergency := channels.ResetStamp(), channels.EmergencySeq()
	current := func() bool {
		return !channels.ResetActive() && !channels.EmergencyActive() &&
			channels.ResetStamp() == stamp && channels.EmergencySeq() == emergency &&
			(msg.ProgramRunID == 0 || dt.ExecController.IsCurrent(msg.ProgramRunID))
	}
	if !current() { return }
	feed, err := dt.ParseProgramFeed(msg.Value)
	if err == nil {
		d := getDeviceForAction(msg)
		if d == nil || (msg.DriveName != "" && d.Name != msg.DriveName) {
			err = fmt.Errorf("feed command: selected drive not found")
		} else if !motionMu.TryLock() {
			err = fmt.Errorf("feed command: position motion is busy")
		} else {
			if current() { err = setRpm(d, feed) }
			motionMu.Unlock()
		}
	}
	if !current() { return }
	if err != nil {
		statusnotifier.Alarm("Feed setting failed: " + err.Error())
		if msg.ProgramRunID != 0 && current() { dt.ExecController.Abort() }
		logger.Error("[FEED] ", err)
		if msg.ProgramRunID == 0 { channels.NotifyCmdComplete() }
		return
	}
	doneDriverAction()
}
