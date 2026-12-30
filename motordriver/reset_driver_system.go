package motordriver

import (
	"fmt"
	dt "EtherCAT/datatypes"
	"sync/atomic"
	"time"

	channels "EtherCAT/channels"
	"EtherCAT/logger"
	"EtherCAT/motordriver/statusnotifier"
)

/*
resetSystemWorker is the single goroutine that handles all system resets.
It reads from channels.ResetDriverSystem and executes the full reset sequence.

RESET SEQUENCE — order is critical for IgH EtherCAT correctness:

  PHASE 1 — Stop motion and listeners (PDO cyclic still running)
    a. stopECSCheck             — unblock any goroutine waiting in ECS loop
    b. stopDriverPolling        — stop 50ms position-poll goroutines
    c. stopPollIOStat           — stop digital-input poll goroutines
    d. stopErrorPolling         — stop error-code poller (no-op when PDO active)
    e. stopDriverActionListener — signal action listener goroutine to exit
    f. stopDriveStatusListener  — signal status keeper goroutine to exit

  PHASE 2 — Guard: abort reset if PDO is not active (no safe SDO fallback)
    If IsPDOActive() == false →log error, re-start listeners, continue.

  PHASE 3 — Fault reset via PDO (cyclic MUST still be running)
    g. PDOFaultResetdis able jog/pos modes, clear drive fault via CiA-402
                       state machine. Cyclic is alive to process controlwords.
    h. Sleep 500ms  allow state machine to settle to Operation Enabled.

  PHASE 4 Restart listeners
    i. pollDrivePosition / pollIOStat / initDriverActionListener /
       startDriverStatusListener

  PDO IS MANDATORY THERE IS NO SDO FALLBACK AT RUNTIME:
    IgH EtherCAT has no ecrt_master_deactivate(). After ecrt_master_activate()
    the master owns the bus. SDO mailbox responses require ecrt_master_receive()
    to be running in the cyclic task. Stopping the cyclic before SDO calls
    causes those calls to block forever. If PDO failed to start during InitMaster,
    the process must be restarted no safe SDO recovery path exists at runtime.
*/

var systemResetInProgress atomic.Bool

// Reset watchdog. Every Reset press must end with reset_done: the HMI keeps
// all buttons (Reset included) disabled until it arrives. If one step of the
// reset never returns, the watchdog still releases the HMI, raises an alarm
// and logs the exact step it is stuck in.
// Normal reset: under 1 s. Worst case with every step waiting its full
// limit: about 30 s. 45 s therefore only fires on a real hang.
const resetWatchdogTimeout = 45 * time.Second

var (
	resetStage atomic.Value // string: step currently running
	resetRunID atomic.Uint64
	resetStuck atomic.Bool
)

func setResetStage(stage string) {
	resetStage.Store(stage)
	logger.Debug("[RESET] stage: ", stage)
}

func currentResetStage() string {
	s, _ := resetStage.Load().(string)
	return s
}

var resetWatchdogNow = func(id uint64) <-chan time.Time { return time.After(resetWatchdogTimeout) }

func resetWatchdog(id uint64) {
	<-resetWatchdogNow(id)
	if !systemResetInProgress.Load() || resetRunID.Load() != id {
		return // finished normally
	}
	stage := currentResetStage()
	resetStuck.Store(true)
	logger.Error("[RESET] not finished after ", resetWatchdogTimeout, " - stuck at step: ", stage)
	statusnotifier.SocketMessage("reset_done", "reset failed")
	statusnotifier.Alarm("Reset did not finish (stuck at: " + stage + ") - restart the application")
}

type resetHardwareLimitState struct {
	pot       bool
	not       bool
	available bool
}

func listenSystemReset() {
	// A reset request must never block the socket/GPIO/action goroutine.
	channels.ResetDriverSystem = make(chan bool, 1)
	go resetSystemWorker()
}

func rejectNativeLiveReset() bool {
    if !nativeLiveTransportInhibited() { return false }
    channels.TriggerEmergency()
    statusnotifier.SocketMessage("reset_done", "reset failed")
    statusnotifier.Alarm(nativeLiveInhibitAlarm)
    return true
}

func performSysReset(checkMotorRunning bool) {
    if rejectNativeLiveReset() { return }
	if channels.ResetDriverSystem == nil {
		statusnotifier.SocketMessage("reset_done", "reset failed")
		statusnotifier.Alarm("Reset worker not initialized")
		return
	}
	if checkMotorRunning {
		for _, dev := range masterDevices {
			stat := getCurrentDriverStatus(dev.Name)
			if stat.isMotorRunning {
				logger.Info("Unable to do system reset, motor", dev.Name, "is running")
				statusnotifier.Alarm("Unable to do system reset, motor " + dev.Name + " is running")
				statusnotifier.SocketMessage("reset_done", "reset failed")
				return
			}
		}
	}
	if systemResetInProgress.Load() || channels.ResetActive() {
		if resetStuck.Load() {
			// The running reset is stuck: answer this press so the HMI is not
			// locked again, and say why.
			logger.Error("[RESET] previous reset still stuck at step: ", currentResetStage())
			statusnotifier.SocketMessage("reset_done", "reset failed")
			statusnotifier.Alarm("Reset did not finish (stuck at: " + currentResetStage() + ") - restart the application")
			return
		}
		// The running reset sends reset_done for this press too.
		logger.Info("System reset already in progress, dropping duplicate request")
		return
	}
	if !channels.BeginReset() {
		return
	}
	// Invalidate the old run BEFORE releasing any wait or rebuilding channels.
	dt.ExecController.Abort()
	abortSequences("RESET")
	stopECSCheck()
	ZeroJogSpeedNow("RESET")
	select {
	case channels.ResetDriverSystem <- true:
	default:
		// A legacy direct request may already be queued; the worker owns
		// this gate and will release it when that request is finished.
		logger.Warn("System reset already queued")
	}
}

func resetSystemWorker() {
	for {
		msg := <-channels.ResetDriverSystem
		if !msg {
			// Stop the worker goroutine. Nothing in production code sends
			// false on this channel today — InitMaster starts this worker
			// once and it runs for the life of the process — so this path
			// only matters for tests that spin up a throwaway instance and
			// need a clean way to shut it down afterward.
			logger.Debug("stopping reset system worker")
			return
		}

		// Also protect legacy callers which send directly to ResetDriverSystem.
		channels.BeginReset()
		dt.ExecController.Abort()
		id := resetRunID.Add(1)
		resetStuck.Store(false)
		systemResetInProgress.Store(true)
		go resetWatchdog(id)
		stopRequested := runSystemReset()
		systemResetInProgress.Store(false)
		if !resetStuck.Load() {
			channels.EndReset()
		}
		// Reset discards queued commands, including a step-jog that never ran;
		// unlock the HMI step button too (harmless if it was not locked).
		channels.StepModeComplete()
		resetRunID.Add(1) // retire this run's watchdog
		if resetStuck.Load() {
			logger.Warn("[RESET] finished after the watchdog had already released the HMI")
			// Preserve the gate after a timeout; an operator restart is required.
		}
		if stopRequested {
			logger.Debug("stopping reset system worker")
			return
		}
	}
}

// runSystemReset performs one reset. Its return value reports whether a false
// worker-stop message was received while duplicate reset requests were drained.
func runSystemReset() (stopRequested bool) {
    if rejectNativeLiveReset() { return false }
	logger.Info("resetting driver system....")

	// Capture hardware limits before stopping listeners or cycling the servo.
	// The A6 input word can briefly look inactive during CiA-402 recovery even
	// while the physical NOT/POT switch remains held.
	preResetLimits := make(map[*MasterDevice]resetHardwareLimitState, len(masterDevices))
	for _, dev := range masterDevices {
		if dev == nil {
			continue
		}
		pot, not, available := readHardwareLimitState(dev)
		preResetLimits[dev] = resetHardwareLimitState{pot: pot, not: not, available: available}
		logger.Info(fmt.Sprintf("[RESET-LIMIT] pre-reset: %s di=0x%08X available=%v POT=%v NOT=%v",
			dev.Name, uint32(dev.PDODI.Load()), available, pot, not))
	}

	// Invalidate execution first; completion is no longer permission to advance.
	dt.ExecController.Abort()
	abortSequences("RESET")
	setResetStage("stop ECS wait / position polling")
	stopECSCheck()
	channels.NotifyCmdComplete()
	channels.ReleaseSingleModeWait()
	if channels.ResetProgramFunc != nil {
		channels.ResetProgramFunc()
	}
	drainActionQueue()
	stopDriverPolling()
	setResetStage("stop action listener")
	stopDriverActionListener()
	waitForFlagFalse(&isActionListening, 2*time.Second, "listenDriverAction")
	if isActionListening.Load() {
		resetStuck.Store(true)
		statusnotifier.SocketMessage("reset_done", "reset failed")
		statusnotifier.Alarm("Reset failed: driver action listener did not exit; restart required")
		return false
	}
	// The action listener starts program moves in separate goroutines.
	// Wait for the active move to unwind while the status listener is alive.
	setResetStage("wait for pending move")
	deadline := time.Now().Add(3 * time.Second)
	for !motionMu.TryLock() {
		if time.Now().After(deadline) {
			resetStuck.Store(true)
			statusnotifier.SocketMessage("reset_done", "reset failed")
			statusnotifier.Alarm("Reset failed: pending move did not exit; restart required")
			return false
		}
		time.Sleep(10 * time.Millisecond)
	}
	motionMu.Unlock()
	setResetStage("wait for program executor")
	if channels.ProgramQuiescedFunc != nil {
		deadline := time.Now().Add(3 * time.Second)
		for !channels.ProgramQuiescedFunc() {
			if time.Now().After(deadline) {
				resetStuck.Store(true)
				statusnotifier.SocketMessage("reset_done", "reset failed")
				statusnotifier.Alarm("Reset failed: program executor did not exit; restart required")
				return false
			}
			time.Sleep(10 * time.Millisecond)
		}
	}
	setResetStage("stop status listener")
	stopDriveStatusListener()
	waitForFlagFalse(&isStatusListening, 2*time.Second, "listenDriverStatus")
	if isStatusListening.Load() {
		resetStuck.Store(true)
		statusnotifier.SocketMessage("reset_done", "reset failed")
		statusnotifier.Alarm("Reset failed: status listener did not exit; restart required")
		return false
	}
	setResetStage("stop error / IO polling")
	stopErrorPolling()
	stopPollIOStat()
	setResetStage("release waiting program command")
	channels.NotifyCmdComplete()
	channels.ReleaseSingleModeWait()

	if !IsPDOActive() {
		logger.Error("[RESET] FATAL: PDO cyclic is not active — restart required")
		statusnotifier.Alarm("Reset failed: EtherCAT PDO not active — restart required")
		statusnotifier.SocketMessage("reset_done", "reset failed")
		restartResetListeners()
		return false
	}

	// Clear state left behind by emergency/quick-stop before recovering the
	// CiA-402 state machine. Otherwise the next move can remain cancelled or
	// the PDO loop can keep requesting Profile Velocity mode.
	for _, dev := range masterDevices {
		if dev == nil {
			continue
		}
		dev.posMoveAborted.Store(false)
		dev.desiredOpMode.Store(0)
	}

	// The operator pressed Reset: stop/reset messages were queued above, the
	// aborted program has been invalidated (EmergencySeq changed), and the
	// drive state is being recovered. Motion may be accepted again.
    if rejectNativeLiveReset() {
        restartResetListeners()
        return false
    }
    channels.ClearEmergency()
    if rejectNativeLiveReset() {
        restartResetListeners()
        return false
    }

	// A plain fault reset only touches drives with statusword bit 3 set. The
	// servo cycle also recovers non-faulted drives stuck after jog/quick-stop.
	setResetStage("servo cycle")
	forceServoCycle(masterDevices)
	setResetStage("drive fault reset")
	resetOK := PDOFaultReset(masterDevices)

	// Direct channel writers can still queue duplicates; discard true requests.
	// Preserve a false test/shutdown message rather than accidentally swallowing it.
	for {
		select {
		case request := <-channels.ResetDriverSystem:
			if !request {
				stopRequested = true
			}
		default:
			goto drained
		}
	}

drained:
	time.Sleep(100 * time.Millisecond)
	setResetStage("restart listeners")
	restartResetListeners()

	// Clear latched POT/NOT and transient motion state only after the status
	// listener is running again; notifyDriverStatus is otherwise a no-op.
	for _, dev := range masterDevices {
		if dev != nil {
			notifyDriverStatus("reset", "", dev)
		}
	}
	pollDriveError(masterDevices)

	setResetStage("post-reset drive check")
	allOperational := true
	postResetAlarm := ""
	for _, dev := range masterDevices {
		if dev == nil {
			continue
		}
		sw := uint16(dev.PDOStatus.Load() & 0xFFFF)
		heldClamped := holdClampOnReset(dev)
		if heldClamped {
			// Servo is intentionally left OFF; wait for it to settle there.
			sw = waitHeldClampReady(dev, 500*time.Millisecond)
		}
		logger.Info(fmt.Sprintf("[RESET] post-reset check: %s sw=0x%04X pds=0x%02X held_clamped=%v",
			dev.Name, sw, sw&0x006F, heldClamped))
		if sw&0x0008 != 0 {
			allOperational = false
			errorCode := int(dev.PDOErr.Load() & 0xFFFF)
			if errorCode != 0 {
				postResetAlarm = FormatErrorCode(errorCode)
				statusnotifier.DriverError(errorCode)
			} else {
				postResetAlarm = fmt.Sprintf("Drive fault persists after reset (sw=0x%04X)", sw)
			}
		} else if (heldClamped && !heldClampStateOK(sw)) || (!heldClamped && sw&0x006F != 0x0027) {
			allOperational = false
			postResetAlarm = fmt.Sprintf("Drive not operational after reset (sw=0x%04X)", sw)
		} else {
			pot, not, available := readHardwareLimitState(dev)
			if before, ok := preResetLimits[dev]; ok && before.available {
				available = true
				pot = pot || before.pot
				not = not || before.not
			}
			logger.Info(fmt.Sprintf("[RESET-LIMIT] post-reset: %s di=0x%08X available=%v POT=%v NOT=%v",
				dev.Name, uint32(dev.PDODI.Load()), available, pot, not))

			if !available || (!pot && !not) {
				continue
			}

			allOperational = false
			switch {
			case pot && not:
				notifyDriverStatus("pot_not_exceeded", "POT", dev)
				postResetAlarm = "POT and NOT Limit Exceeded"
			case pot:
				notifyDriverStatus("pot_not_exceeded", "POT", dev)
				postResetAlarm = "POT Limit Exceeded"
			case not:
				notifyDriverStatus("pot_not_exceeded", "NOT", dev)
				postResetAlarm = "NOT Limit Exceeded"
			}
		}
	}

	logger.Info("resetting driver completed....")
	setResetStage("done")
    if rejectNativeLiveReset() { return stopRequested }
    if !resetOK || !allOperational {
		if allOperational {
			postResetAlarm = "Drive fault could not be cleared — check alarm code and try again"
		}
		// reset_done may clear the UI's local alarm; reassert the still-active
		// hardware/fault alarm afterwards so it remains authoritative.
		statusnotifier.SocketMessage("reset_done", "reset failed")
		statusnotifier.Alarm(postResetAlarm)
	} else {
		statusnotifier.SocketMessage("reset_done", "reset completed")
		// Alarm("No Alarms") alone leaves the cached error code (e.g. 87 after a
		// hardware emergency) in place, and the server replays it to the UI on
		// the next get_current_alarm. Clear it with the alarm.
		statusnotifier.ClearDriveError()
		statusnotifier.Alarm("No Alarms")
	}
	return stopRequested
}

// readHardwareLimitState mirrors the live PDO input mapping used by each
// driver's I/O listener.
func readHardwareLimitState(device *MasterDevice) (pot, not, available bool) {
	if device == nil || !device.Device.StopWhenHWPOTNOT || !device.PdoDIReady {
		return false, false, false
	}
	di := uint32(device.PDODI.Load())
	switch device.Driver.(type) {
	case A6Minas, *A6Minas:
		return (di & (1 << 1)) == 0, (di & (1 << 2)) == 0, true
	default:
		// Delta, Nidec and Veichi use active-high 0x60FD:
		// bit 1=POT and bit 0=NOT.
		return (di & (1 << 1)) != 0, (di & (1 << 0)) != 0, true
	}
}

func restartResetListeners() {
	startDriverStatusListener()
	initDriverActionListener()
	pollDrivePosition(masterDevices)
	pollIOStat(masterDevices)
}

// StopSystem stops all listeners and powers off drives cleanly. Use the
// same lifecycle owner as InitMaster and StopPDOCyclic so duplicate OTA/
// signal teardown cannot race bring-up or another listener shutdown.
func StopSystem() {
	pdoCyclicMu.Lock()
	defer pdoCyclicMu.Unlock()
	if !HasDriverConnected() {
		return
	}
	stopECSCheck()
	stopDriverPolling()
	stopPollIOStat()
	stopDriverActionListener()
	stopDriveStatusListener()
	stopErrorPolling()
	channels.WriteCommandExecInput("reset", "")
	channels.NotifyCmdComplete()
	// ShutdownMasters implements the 3-phase PDO shutdown:
	// arm pdoShutdownActive → poll PDS safe → StopPDOCyclic + ecrt_release_master.
	// This is the only correct way to stop without triggering Err88.2.
	shutdownMastersLocked()
}

// ResetNow handles a reset request immediately (HMI / CMM / hardware input).
func ResetNow(checkMotorRunning bool) {
	// Admission closes synchronously; the recovery worker remains asynchronous.
	performSysReset(checkMotorRunning)
}

// ZeroJogSpeedNow sets the jog speed of every jogging drive to 0 directly in
// the cyclic data, without going through the action queue. Used when a
// "jog released" could not be queued: the table must never keep jogging.
func ZeroJogSpeedNow(reason string) {
	for _, d := range getMasterDevices() {
		if d != nil && d.IsJogEnabled() {
			_ = d.SetTargetVelocityPDO(0)
			logger.Warn("[PRIORITY] ", reason, ": jog speed set to 0 for drive ", d.Name)
		}
	}
}
