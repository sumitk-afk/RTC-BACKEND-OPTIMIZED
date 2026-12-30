package motordriver

/*
#cgo CFLAGS: -g -Wall -I/opt/etherlab/include -I/home/pi/gosrc/src/EtherCAT
#cgo LDFLAGS: -L/home/pi/gosrc/src/EtherCAT -L/opt/etherlab/lib/ -lethercatinterface -lethercat -lrt
#include "ecrt.h"
#include "ethercatinterface.h"
#include <pthread.h>
#include <sched.h>
#include <errno.h>
#include <stdint.h>
#include <time.h>

// CLOCK_MONOTONIC is unaffected by wall-clock changes. Return negative errno
// on read failure; clock_nanosleep itself returns a positive error number.
static int64_t pdo3b_monotonic_ns(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        return -(int64_t)errno;
    return (int64_t)ts.tv_sec * 1000000000LL + (int64_t)ts.tv_nsec;
}

static int pdo3b_sleep_until_ns(int64_t deadline_ns) {
    struct timespec deadline;
    int rc;
    if (deadline_ns < 0)
        return EINVAL;
    deadline.tv_sec = (time_t)(deadline_ns / 1000000000LL);
    deadline.tv_nsec = (long)(deadline_ns % 1000000000LL);
    do {
        // Restart the SAME absolute deadline on an interrupted system call.
        rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, NULL);
        if (rc == EINTR) {
            int64_t now = pdo3b_monotonic_ns();
            if (now < 0)
                return (int)-now;
            if (now >= deadline_ns)
                return 0;
        }
    } while (rc == EINTR);
    return rc;
}

// Phase 3B.2.1: keep the temporary IgH domain state on the C stack.
// Previously &domState crossed cgo every cycle, which can force a Go heap
// allocation per axis per tick. The scalar preserves the exact wc_state.
// Keep the process/state call order and domain ownership unchanged.
static int pdo_process_domain_wc_state(ec_domain_t *domain) {
    ec_domain_state_t state = {0};
    ecrt_domain_process(domain);
    ecrt_domain_state(domain, &state);
    return (int)state.wc_state;
}

static int set_realtime_priority() {
    struct sched_param param;
    param.sched_priority = 80;
    return pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
}
static int get_realtime_priority(int *policy, int *priority) {
    struct sched_param param;
    int rc = pthread_getschedparam(pthread_self(), policy, &param);
    if (rc == 0) *priority = param.sched_priority;
    return rc;
}
*/
import "C"

import (
	channels "EtherCAT/channels"
	logger "EtherCAT/logger"
	"EtherCAT/motordriver/statusnotifier"
	"errors"
	"fmt"
	"os"
	"runtime"
	"sync"
	"sync/atomic"
	"syscall"
	"time"
)

// ============================================================
// pdo_cyclic_task.go — Phase 4: Multi-device 1ms cyclic task
//
// WHAT CHANGED FROM SINGLE-DEVICE:
//
//   Before Phase 4, the cyclic goroutine had:
//     d := devices[0]
//     // all reads/writes used d exclusively
//
//   Phase 4 changes this to:
//     for _, d := range devices {
//         // each device processed independently
//     }
//
//   Per-device state (position, status, error code, DI register)
//   moved from package-level globals into MasterDevice.PDO* fields
//   (added in Phase 4 to ether_cat_gateway.go).
//
//   The global getter functions (GetLastPDOPosition etc.) have been
//   removed — all callers now read directly from per-device PDO* atomics
//   (d.PDOPos.Load(), d.PDOStatus.Load(), d.PDODI.Load(), etc.).
//
//   The cyclic task uses d.Driver (per-device IMotorDriver instance)
//   instead of GetMotorDriver() (global single driver) so a Delta
//   on Axis A and a Panasonic on Axis B both get the correct HAL
//   behaviour in the same 1ms tick.
// ============================================================

// cia402NextControlword computes the CiA-402 state machine controlword.
// driver is the per-device IMotorDriver — provides FaultResetControlword()
// which differs between drive brands (A6: 0x0080, Delta: 0x008F).
func cia402NextControlword(status uint16, opEnabled *bool, faultReset bool, driver IMotorDriver) uint16 {
	*opEnabled = false

	// Fault state (bit 3 set) — only send fault reset on rising edge.
	if (status & 0x0008) != 0 {
		if faultReset {
			return driver.FaultResetControlword()
		}
		return 0x0000
	}

	state := status & 0x006F
	switch state {
	case 0x0000, 0x0040: // Not Ready / Switch On Disabled → Shutdown
		return 0x0006
	case 0x0021: // Ready To Switch On → Switch On
		return 0x0007
	case 0x0023: // Switched On → Enable Operation
		return 0x000F
	case 0x0027: // Operation Enabled → stay
		*opEnabled = true
		return 0x000F
	case 0x0007:
		// Quick Stop Active (left behind by an emergency stop, 0x605A = 5/6/7).
		// "Shutdown" (0x0006) is NOT a valid command from this state, so the old
		// default branch left the drive stuck here. Enable Operation (CiA-402
		// transition 16) returns it to Operation Enabled. While the emergency
		// latch is set the cyclic task overrides the controlword, so this only
		// runs after the operator pressed Reset.
		return 0x000F
	default:
		return 0x0006
	}
}

// shutdownControlword returns the controlword used when the servo must be
// brought down (shutdown / multi-turn reset / forced servo cycle). From Quick
// Stop Active the only command that leaves the state is Disable Voltage
// (0x0000); Shutdown (0x0006) is ignored there.
// heldOffControlword is the controlword while the servo is being held OFF
// (shutdown, multiturn reset, forced servo cycle). A fault reset requested by
// PDOFaultReset takes priority while the drive is faulted; without this the
// Shutdown command overwrote the fault reset every cycle and a fault such as
// Err 87 could not be cleared while a clamped table was held through Reset.
// After the fault clears, Shutdown applies again, so the servo stays OFF.
func heldOffControlword(status uint16, faultReset bool, driver IMotorDriver) uint16 {
	if status&0x0008 != 0 && faultReset && driver != nil {
		return driver.FaultResetControlword()
	}
	return shutdownControlword(status)
}

// The Go working-counter constants must match ec_wc_state_t in ecrt.h.
func init() {
	if int(C.EC_WC_ZERO) != wcZero || int(C.EC_WC_INCOMPLETE) != wcIncomplete || int(C.EC_WC_COMPLETE) != wcComplete {
		panic("pdo_input_validity: working-counter constants do not match ecrt.h")
	}
}

func shutdownControlword(status uint16) uint16 {
	if status&0x006F == 0x0007 {
		return 0x0000
	}
	return 0x0006
}

// ============================================================
// Shared cyclic task control variables
// ============================================================

// Phase 3B.2.2A: lifecycle operations are serialized outside the 1 ms path.
// InitMaster holds this mutex through bring-up; startup cleanup calls the
// locked helpers directly. Neither the cyclic worker nor SDO callers take it.
var pdoCyclicMu sync.Mutex
var pdoLifecycle pdoLifecycleState
var nativeMasterAccess masterAccessGate

// A session owns immutable device membership, private stop/done channels and
// exactly one native release callback. No in-process restart is supported.
type pdoRun struct {
	devices      []*MasterDevice
	stop         chan struct{}
	done         chan struct{}
	release      func()
	nativeReady  chan struct{}
	nativeFailed chan error
}

type pdoLifecycleState struct {
	run           *pdoRun
	initAttempted bool
	retired       bool
}

// The gate protects non-cyclic native access against teardown, not against
// other SDO operations. It never holds a Go mutex across a native call.
type masterAccessGate struct {
	mu       sync.Mutex
	sealed   bool
	inFlight int
}

func (g *masterAccessGate) enter() bool {
	g.mu.Lock()
	defer g.mu.Unlock()
	if g.sealed {
		return false
	}
	g.inFlight++
	return true
}

func (g *masterAccessGate) leave() {
	g.mu.Lock()
	g.inFlight--
	g.mu.Unlock()
}

func (g *masterAccessGate) seal() {
	g.mu.Lock()
	g.sealed = true
	g.mu.Unlock()
}

func (g *masterAccessGate) idle() bool {
	g.mu.Lock()
	defer g.mu.Unlock()
	return g.inFlight == 0
}

// Only called by a lifecycle owner holding pdoCyclicMu (isolated state in
// unit tests). A timeout permanently retires this session: no retry/release
// while the old worker may still use C, even if another caller requests stop.
func (s *pdoLifecycleState) stop(gate *masterAccessGate, timeout time.Duration) error {
	run := s.run
	if run == nil {
		return nil
	}
	s.retired = true
	s.run = nil
	gate.seal()
	close(run.stop)
	timer := time.NewTimer(timeout)
	defer timer.Stop()
	select {
	case <-run.done:
	case <-timer.C:
		return errors.New("cyclic worker did not exit before timeout")
	}
	if !gate.idle() {
		return errors.New("native SDO access still in flight")
	}
	run.release()
	return nil
}

var (
	pdoActive atomic.Bool

	// lastPDOTickNanos is a global heartbeat for the multi-device cyclic task.
	// It is updated once per successful 1ms tick after all devices have been
	// processed. Per-device PDO feedback still lives on MasterDevice.
	lastPDOTickNanos   atomic.Int64
	pdoWatchdogRunning atomic.Bool
)

// IsPDOActive returns true when the cyclic task is running.
func IsPDOActive() bool { return pdoActive.Load() }

// legacyFirstDevice returns axis-0 for backward-compatible helper wrappers.
// New multi-drive code should read from the specific *MasterDevice instead.
func legacyFirstDevice() *MasterDevice {
	devices := getMasterDevices()
	if len(devices) == 0 {
		return nil
	}
	return devices[0]
}

// Backward-compatible PDO getters retained from the SDO/PDO build.
// They intentionally read axis-0 only; use dev.PDO* fields for generic multi-drive code.
func GetLastPDOPosition() int32 {
	if d := legacyFirstDevice(); d != nil {
		return d.PDOPos.Load()
	}
	return 0
}
func GetLastPDOStatusword() uint16 {
	if d := legacyFirstDevice(); d != nil {
		return uint16(d.PDOStatus.Load() & 0xFFFF)
	}
	return 0
}
func GetLastPDOErrorCode() uint16 {
	if d := legacyFirstDevice(); d != nil {
		return uint16(d.PDOErr.Load() & 0xFFFF)
	}
	return 0
}
func GetLastPDOVelocityActual() int32 { return 0 } // HAL PDO layout does not currently map 0x606C.
func GetLastPDODigitalInputs() uint32 {
	if d := legacyFirstDevice(); d != nil {
		return d.PDODI.Load()
	}
	return 0
}

// PDOTickAge returns the duration since the cyclic task's last successful tick.
func PDOTickAge() time.Duration {
	last := lastPDOTickNanos.Load()
	if last == 0 {
		return 0
	}
	return time.Duration(time.Now().UnixNano() - last)
}

// PDOHealthy reports whether the cyclic heartbeat is fresh.
func PDOHealthy() (healthy bool, age time.Duration) {
	if nativeLiveActive.Load() && nativeLiveInhibited.Load() { return false, PDOTickAge() }
	if !pdoActive.Load() {
		return true, 0
	}
	age = PDOTickAge()
	return age < 50*time.Millisecond, age
}

// ============================================================
// PDOFaultReset — clears drive faults via PDO atomics.
//
// Phase 4 fix: iterates ALL devices in the slice and resets each one
// that is actually in fault state. Previously used devices[0] only —
// meaning Axis B faults were reset on Axis A.
//
// Per-device FaultResetMu prevents two goroutines from running fault
// reset on the SAME device simultaneously, while allowing Axis A and
// Axis B to fault-reset concurrently (different mutexes).
//
// Returns true if ALL faulted devices cleared successfully.
// ============================================================
func PDOFaultReset(devices []*MasterDevice) bool {
	if nativeLiveActive.Load() && nativeLiveInhibited.Load() { return false }
	if len(devices) == 0 || !pdoActive.Load() {
		return false
	}

	allCleared := true
	for _, d := range devices {
		// Only attempt reset on devices that are actually in fault (bit3=1).
		if uint16(d.PDOStatus.Load()&0xFFFF)&0x0008 == 0 {
			continue
		}

		// Per-device mutex — does not block other devices.
		if !d.FaultResetMu.TryLock() {
			logger.Warn("[PDO-RESET] concurrent reset on", d.Name, "— skipping (already in progress)")
			allCleared = false
			continue
		}

		cleared := resetOneFaultedDevice(d)
		d.FaultResetMu.Unlock()

		if !cleared {
			allCleared = false
		}
	}
	return allCleared
}

// resetOneFaultedDevice runs the CiA-402 fault reset sequence on a single device.
// Must be called with d.FaultResetMu held. Not exported — use PDOFaultReset.
func resetOneFaultedDevice(d *MasterDevice) bool {
	d.EnableJogPDO(false)
	d.EnablePosPDO(false)
	d.desiredTargetVelocity.Store(0)
	_ = d.SetTargetPositionPDO(d.PDOPos.Load())
	d.pdoFaultResetActive.Store(true)
	defer d.pdoFaultResetActive.Store(false)

	time.Sleep(50 * time.Millisecond)

	faultCleared := false
	timeout := time.Now().Add(2 * time.Second)
	for time.Now().Before(timeout) {
		if uint16(d.PDOStatus.Load()&0xFFFF)&0x0008 == 0 {
			faultCleared = true
			break
		}
		time.Sleep(20 * time.Millisecond)
	}

	// FIX (Bug 6): Do NOT zero desiredDigOutMask/Val unconditionally.
	//
	// The old code stored (mask=0, val=0) twice — once before the 500ms sleep
	// and once after — on every fault reset regardless of whether a brake was
	// held open by a digital output. On machines where the brake solenoid is
	// driven by 0x60FE bit 1 (breakBit=0x00000002), this silently released the
	// brake without calling breakOn(). If the axis is vertical or on an incline,
	// the load would drop under gravity the moment a drive fault was reset.
	//
	// The original intent was to release any finish-signal or clamp output that
	// might have been left asserted when the fault occurred mid-cycle. The correct
	// approach is to preserve the brake bit and only clear non-brake outputs.
	//
	// Fix: read the current desiredDigOutVal, mask out only the non-brake bits,
	// and store back. The brake bit is left unchanged — if it was ON before the
	// fault, it stays ON through the reset. If clamp/declamp logic later decides
	// to release it, it must do so explicitly via breakOff().
	const brakeBitMask = uint32(0x00000002) // matches breakBit in break.go
	currentVal := d.desiredDigOutVal.Load()
	preserveBrake := currentVal & brakeBitMask
	// Clear all non-brake output bits (finish signal, clamp solenoid, etc.)
	// that may have been left asserted when the fault occurred mid-cycle.
	d.desiredDigOutMask.Store(brakeBitMask) // only drive the brake output
	d.desiredDigOutVal.Store(preserveBrake) // keep brake state as-is
	time.Sleep(500 * time.Millisecond)
	// After 500ms settle, restore full mask so normal motion can use all outputs.
	d.desiredDigOutMask.Store(0xFFFFFFFF)
	d.desiredDigOutVal.Store(preserveBrake) // brake state still preserved

	if !faultCleared {
		logger.Warn("[PDO-RESET]", d.Name, "fault reset timed out — sw=",
			fmt.Sprintf("0x%04X", uint16(d.PDOStatus.Load())),
			"— drive may require power cycle")
		return false
	}

	timeout2 := time.Now().Add(1 * time.Second)
	for time.Now().Before(timeout2) {
		if uint16(d.PDOStatus.Load()&0xFFFF)&0x006F == 0x0027 {
			break
		}
		time.Sleep(20 * time.Millisecond)
	}

	d.PDOErr.Store(0)
	logger.Info("[PDO-RESET]", d.Name, "complete. sw=",
		fmt.Sprintf("0x%04X", uint16(d.PDOStatus.Load())))
	return true
}

// ============================================================
// StopPDOCyclic — signals stop and blocks until all drives
// reach a safe PDS state, then releases the EtherCAT master.
// ============================================================
func StopPDOCyclic() {
	pdoCyclicMu.Lock()
	defer pdoCyclicMu.Unlock()
	stopPDOCyclicLocked()
}

func stopPDOCyclicLocked() {
	run := pdoLifecycle.run
	if run == nil {
		return
	}
	// Seal native access before publishing inactive. Legacy SDO fallbacks
	// triggered by !IsPDOActive must not touch a retiring master.
	nativeMasterAccess.seal()
	pdoActive.Store(false)
	setDriverConnectionStatus("ERROR")
	timeout := time.Duration(len(run.devices))*2*time.Second + time.Second
	if err := pdoLifecycle.stop(&nativeMasterAccess, timeout); err != nil {
		logger.Error("[PDO] StopPDOCyclic: ", err, "; master left to process teardown, restart required")
		return
	}
	logger.Info("[PDO] StopPDOCyclic: goroutine exited cleanly")
	logger.Info("[PDO-LIFECYCLE] master released exactly once")
}

// PDOSetDigitalOutputOnDevice queues a digital output write on a specific device.
// This is the canonical per-device version — all callers should use this.
func PDOSetDigitalOutputOnDevice(dev *MasterDevice, mask uint32, val uint32) {
	if dev == nil || !dev.PdoDigOutReady {
		return
	}
	dev.desiredDigOutMask.Store(mask)
	dev.desiredDigOutVal.Store(val)
	fmt.Printf("[PDO-DIGOUT] queued mask=0x%08X val=0x%08X\n", mask, val)
}

// PDOUpdateDigitalOutputBits atomically changes only the requested output
// bits. The full output word is then written by the cyclic task. This prevents
// the brake bit, FIN bit and any other active digital outputs from clearing
// one another when different procedures update 0x60FE concurrently.
func PDOUpdateDigitalOutputBits(dev *MasterDevice, bits uint32, set bool) uint32 {
	if dev == nil || !dev.PdoDigOutReady {
		return 0
	}

	for {
		oldValue := dev.desiredDigOutVal.Load()
		newValue := oldValue
		if set {
			newValue |= bits
		} else {
			newValue &^= bits
		}

		if dev.desiredDigOutVal.CompareAndSwap(oldValue, newValue) {
			dev.desiredDigOutMask.Store(0xFFFFFFFF)
			logger.Debugf(
				"[PDO-DIGOUT-RMW] drive=%s bits=0x%08X set=%t old=0x%08X new=0x%08X mask=0xFFFFFFFF",
				dev.Name, bits, set, oldValue, newValue)
			return newValue
		}
	}
}

// PDOSetDigitalOutput is a legacy wrapper kept for backward compatibility.
// All existing callers pass []*MasterDevice{specificDevice} — a single-element
// slice with the correct device — so devices[0] here is always the intended
// target, not an axis-0 assumption. New code should call PDOSetDigitalOutputOnDevice.
func PDOSetDigitalOutput(devices []*MasterDevice, mask uint32, val uint32) {
	if len(devices) == 0 {
		return
	}
	PDOSetDigitalOutputOnDevice(devices[0], mask, val)
}

// PDOSetDigitalOutputForDevice routes by drive name with devices[0] fallback.
// Use when you have a name but not a direct pointer.
func PDOSetDigitalOutputForDevice(driveName string, mask uint32, val uint32) {
	allDevices := getMasterDevices()
	if len(allDevices) == 0 {
		return
	}
	var target *MasterDevice
	for _, d := range allDevices {
		if d.Name == driveName {
			target = d
			break
		}
	}
	if target == nil {
		target = allDevices[0]
	}
	PDOSetDigitalOutputOnDevice(target, mask, val)
}

// Phase 3B.2.2B is an opt-in synchronous data-plane adapter. The Go
// worker remains the sole process-data owner; no native worker or mailbox
// is started. Keep direct as the default until hardware validation.
func pdoBatchedIO(mode string) bool {
	return mode == "batched"
}

const (
	pdoFBStatus   = uint32(C.PDO_FB_STATUS)
	pdoFBPosition = uint32(C.PDO_FB_POSITION)
	pdoFBError    = uint32(C.PDO_FB_ERROR)
	pdoFBDI       = uint32(C.PDO_FB_DI)
	pdoFBMode     = uint32(C.PDO_FB_MODE)
	pdoWriteU16   = uint32(C.PDO_WRITE_U16)
	pdoWriteS8    = uint32(C.PDO_WRITE_S8)
	pdoWriteS32   = uint32(C.PDO_WRITE_S32)
	pdoWriteU32   = uint32(C.PDO_WRITE_U32)
)

func pdoFeedbackLayout(d *MasterDevice) C.PdoFeedbackLayout {
	var present uint32
	if d.PdoStatusReady {
		present |= pdoFBStatus
	}
	if d.PdoReady {
		present |= pdoFBPosition
	}
	if d.PdoErrorReady {
		present |= pdoFBError
	}
	if d.PdoDIReady {
		present |= pdoFBDI
	}
	if d.PdoOpModeDisplayReady {
		present |= pdoFBMode
	}
	return C.PdoFeedbackLayout{
		present:         C.uint32_t(present),
		status_offset:   d.OffStatus,
		position_offset: d.OffPos,
		error_offset:    d.OffErrorCode,
		di_offset:       d.OffDigitalInputs,
		mode_offset:     d.OffOpModeDisplay,
	}
}

// Each tick starts with an empty write list. A list (not a complete
// replacement image) preserves untouched optional PDOs and PP write order.
// Native-live diagnostics are best-effort, never block command production.
// A single bounded queue belongs to one observer; only that observer writes it.
type pdoLiveDiagnostics struct {
    queue chan func()
    dropped uint64
}

func (d *pdoLiveDiagnostics) emit(fn func()) {
    if d == nil { fn(); return } // preserve legacy log behavior
    select {
    case d.queue <- fn:
    default: d.dropped++
    }
}

type pdoOutputWriter struct {
    diagnostics *pdoLiveDiagnostics
	pd      *C.uint8_t
	batched bool
	frame   C.PdoCommandFrame
	frameOnly bool
	overflow bool
}

func (w *pdoOutputWriter) appendWrite(kind uint32, offset C.uint, bits uint32) {
	// Current branches emit at most six writes. Flush if a future branch
	// grows beyond the fixed capacity; never drop or overwrite an operation.
	if int(w.frame.count) == len(w.frame.ops) {
		if w.frameOnly { w.overflow = true; return }
		w.flush()
	}
	w.frame.ops[int(w.frame.count)] = C.PdoWriteOp{
		kind: C.uint32_t(kind), offset: offset, bits: C.uint32_t(bits),
	}
	w.frame.count++
}

func (w *pdoOutputWriter) writeU16(offset C.uint, value C.uint16_t) {
	if !w.batched {
		C.write_u16(w.pd, offset, value)
		return
	}
	w.appendWrite(pdoWriteU16, offset, uint32(value))
}

func (w *pdoOutputWriter) writeS8(offset C.uint, value C.int8_t) {
	if !w.batched {
		C.write_s8(w.pd, offset, value)
		return
	}
	w.appendWrite(pdoWriteS8, offset, uint32(uint8(value)))
}

func (w *pdoOutputWriter) writeS32(offset C.uint, value C.int32_t) {
	if !w.batched {
		C.write_s32(w.pd, offset, value)
		return
	}
	w.appendWrite(pdoWriteS32, offset, uint32(value))
}

func (w *pdoOutputWriter) writeU32(offset C.uint, value C.uint32_t) {
	if !w.batched {
		C.write_u32(w.pd, offset, value)
		return
	}
	w.appendWrite(pdoWriteU32, offset, uint32(value))
}

func (w *pdoOutputWriter) flush() {
	if w.frame.count == 0 {
		return
	}
	// The typed builder above can only produce valid operations on the
	// already-validated domain. C validates before any write. If it rejects
	// a frame, replay the builder's ordered operations through the old path.
	if C.pdo_apply_command(w.pd, w.frame) != 0 {
		logger.Warn("[PDO-IO] batched write rejected; replaying direct writes")
		for i := 0; i < int(w.frame.count); i++ {
			op := w.frame.ops[i]
			switch uint32(op.kind) {
			case pdoWriteU16:
				C.write_u16(w.pd, op.offset, C.uint16_t(op.bits))
			case pdoWriteS8:
				C.write_s8(w.pd, op.offset, C.int8_t(op.bits))
			case pdoWriteS32:
				C.write_s32(w.pd, op.offset, C.int32_t(op.bits))
			case pdoWriteU32:
				C.write_u32(w.pd, op.offset, op.bits)
			}
		}
	}
	w.frame.count = 0
}

// buildPDOOutputs is shared by the established Go-owned loop and the
// opt-in native transport. The writer preserves the original write order.
func buildPDOOutputs(d *MasterDevice, status uint16, latchCounter *int, output *pdoOutputWriter) {
	// ── CiA-402 state machine ─────────────────────────────
	// d.Driver is the per-device IMotorDriver instance set by
	// InitMaster(). FaultResetControlword() is drive-specific:
	//   A6Minas:     0x0080
	//   DeltaASDA2E: 0x008F
	opEnabled := false
	doFaultReset := d.pdoFaultResetActive.Load()
	cw := cia402NextControlword(status, &opEnabled, doFaultReset, d.Driver)

	// Throttle gate: fires at most every 500ms when jog is active.
	// Both [PDO-DBG] and [PDO-JOG] share this decision so they
	// always print together and the timestamp is updated only once.
	shouldJogLog := false
	if d.IsJogEnabled() {
		now := time.Now().UnixNano()
		last := d.PDODebugLog.Load()
		if now-last > int64(500*time.Millisecond) {
			d.PDODebugLog.Store(now)
			shouldJogLog = true
			name, enabled := d.Name, opEnabled
            cmd, vel, pos := uint16(d.desiredControlWord.Load()&0xFFFF), d.desiredTargetVelocity.Load(), d.PDOPos.Load()
            output.diagnostics.emit(func() {
                logger.Info(fmt.Sprintf("[PDO-DBG] %s status=0x%04X opEnabled=%v cw=0x%04X vel=%d pos=%d",
                    name, status, enabled, cmd, vel, pos))
            })
		}
	}

	// ── EMERGENCY: CiA-402 Quick Stop ─────────────────────
	// The emergency latch is set synchronously by the UI/CMM
	// handler, so this reacts within one 1 ms cycle. Quick Stop
	// (controlword bit 2 low) cancels the running trajectory in
	// EVERY operating mode and decelerates with 0x6085 (0x605A = 6,
	// then the drive stays in Quick Stop Active holding position).
	// The previous approach only asked for "mode 3, velocity 0";
	// the drive does not change operating mode mid-move, so a
	// Profile Position move simply ran on to its target.
	// Skipped when the drive is faulted (bit 3): it already stopped.
	emergencyQuickStop := channels.EmergencyActive() && (status&0x0008) == 0

	// ── Write RxPDO (master → drive) ──────────────────────
	if emergencyQuickStop {
		output.writeU16(d.OffControlWord, C.uint16_t(0x0002))
		// Never let a half-finished set-point handshake survive
		// the emergency and fire after recovery.
		d.ppSetpointPending.Store(false)
		(*latchCounter) = 0
	} else if opEnabled {
		switch {
		case d.IsJogEnabled():
			// Profile Velocity (Mode 3)
			cwJog := uint16(d.desiredControlWord.Load() & 0xFFFF)
			if cwJog == 0 || cwJog == 0x000F {
				cwJog = 0x000F
			}
			// d.Driver.JogControlword: per-device HAL
			// A6 → unchanged; Delta → sets ramp bits 4,5,6 (0x0070)
			cwJog = d.Driver.JogControlword(cwJog)

			// LOG actual CW written to drive (not desiredControlWord which is always 0x000F).
			// Fires every 500ms together with [PDO-DBG]. Shows:
			//   actualCW  — what the drive receives (should be 0x007F for Delta)
			//   cmdMode   — mode we commanded to 0x6060
			//   activeMode — mode drive reports via 0x6061 (n/a if not mapped)
			//   driver    — confirms which HAL instance is handling this device
			if shouldJogLog {
				op2 := int8(d.desiredOpMode.Load())
				if op2 == 0 {
					op2 = 3
				}
                name, driver := d.Name, d.Driver
                modeReady, mode := d.PdoOpModeDisplayReady, d.PDOOpModeDisplay.Load()
                vel, pos := d.desiredTargetVelocity.Load(), d.PDOPos.Load()
                output.diagnostics.emit(func() {
                    activeModeStr := "n/a"
                    if modeReady { activeModeStr = fmt.Sprintf("%d", mode) }
                    logger.Info(fmt.Sprintf("[PDO-JOG] %s actualCW=0x%04X cmdMode=%d activeMode=%s vel=%d pos=%d driver=%T",
                        name, cwJog, op2, activeModeStr, vel, pos, driver))
                })
			}

			output.writeU16(d.OffControlWord, C.uint16_t(cwJog))
			op := int8(d.desiredOpMode.Load())
			if op == 0 {
				op = 3
			}
			output.writeS8(d.OffOpMode, C.int8_t(op))
			vel := d.desiredTargetVelocity.Load()
			output.writeS32(d.OffTargetVel, C.int32_t(vel))
			actual := d.PDOPos.Load()
			output.writeS32(d.OffTargetPos, C.int32_t(actual))
			d.currentTargetPosition.Store(actual)

		case d.IsPosEnabled():
			// Profile Position (Mode 1)
			// goal and its relative flag are read together (one atomic).
			goal, relative := d.loadPPTarget()
			output.writeS8(d.OffOpMode, C.int8_t(1))
			output.writeS32(d.OffTargetPos, C.int32_t(goal))
			output.writeS32(d.OffTargetVel, C.int32_t(0))

			// Panasonic A6 manual SX-DSV03242, Profile Position mode:
			//   1. Write 607Ah target position.
			//   2. Raise 6040h bit4 (new set-point) from 0 to 1.
			//   3. After 6041h bit12 acknowledges, drop bit4 back to 0.
			//   4. Drive clears bit12, then later raises bit10 at target.
			//
			// Keep bit5 (change set immediately) LOW for the normal one-command
			// sequence. We do not queue or replace targets while another PP move
			// is in progress; the executor waits for each move to finish.
			base := uint16(0x000F)
			if relative {
				// Controlword bit 6 (abs/rel) = 1: 607Ah is a relative
				// distance (absolute mode 4 only). It must be stable
				// before and during the bit4 rising edge, so it is part
				// of base for the whole PP sequence.
				base |= 0x0040
			}
			if d.ppSetpointPending.Load() {
				// Profile Position set-point handshake (CiA-402 §9.4.2):
				//
				// Phase 1 (latchCounters < 10): hold bit4 LOW for 10 cycles (~10ms)
				//   so the drive latches the new target position before we assert
				//   the new set-point bit. Writing bit4 HIGH too early causes the
				//   drive to acknowledge the PREVIOUS position, not the new one.
				//
				// Phase 2 (latchCounters >= 10): assert bit4 HIGH (base|0x0010).
				//   Exit when the drive acknowledges (bit12 HIGH) or after 30 cycles.
				//
				// FIX (Bug 8): Do NOT reset latchCounters in the else branch.
				//
				// The old else branch reset (*latchCounter) to 0 on EVERY tick
				// when ppSetpointPending was false. This wiped the counter between
				// consecutive moves. When the next move called SetTargetPositionPDO
				// (which sets ppSetpointPending=true), the counter always started
				// from 0 — adding an unnecessary 10ms Phase 1 delay even when the
				// drive had already stabilised at the previous position and was
				// ready to accept a new set-point immediately.
				//
				// The counter is now only reset when the handshake COMPLETES
				// (ppSetpointPending transitions true→false). Between moves the
				// counter stays at whatever value it was when the last handshake
				// finished — typically 10-30. The next move skips Phase 1 entirely
				// and asserts bit4 HIGH on the first tick, cutting set-point
				// acknowledgement latency from ~10ms to ~1ms on consecutive moves.
				if (*latchCounter) < 10 {
					(*latchCounter)++
					output.writeU16(d.OffControlWord, C.uint16_t(base))
				} else {
					output.writeU16(d.OffControlWord, C.uint16_t(base|0x0010))
					(*latchCounter)++
					if (status&0x1000) != 0 || (*latchCounter) > 30 {
						d.ppSetpointPending.Store(false)
						(*latchCounter) = 0 // reset only on handshake completion
					}
				}
			} else {
				// Manual PP hold state: keep operation enabled, mode 1,
				// target position = last commanded goal, bit4 LOW.
				// This keeps the drive holding the last 607Ah target until
				// the next command calls SetTargetPositionPDO/EnablePosPDO(true)
				// and creates a fresh bit4 rising edge.
				output.writeU16(d.OffControlWord, C.uint16_t(base))
			}
			d.currentTargetPosition.Store(goal)

		default:
			// Standby / Shutdown / Multiturn reset
			if d.pdoShutdownActive.Load() || d.pdoMTResetActive.Load() || d.pdoForcedServoCycleActive.Load() {
				output.writeU16(d.OffControlWord, C.uint16_t(0x0006))
			} else {
				output.writeU16(d.OffControlWord, C.uint16_t(0x000F))
			}
			// HAL: StandbyOpMode is drive-specific.
			//   A6Minas / DeltaASDA2E → Mode 3 (Profile Velocity, vel=0):
			//     silent standby via velocity loop, no jerk, no beeping.
			//   NidecM700 → Mode 8 (CSP): Mode 3 vel=0 causes 0xFF01 drive
			//     trips on Nidec; CSP with position hold is required.
			output.writeS8(d.OffOpMode, C.int8_t(d.Driver.StandbyOpMode()))
			actual := d.PDOPos.Load()
			output.writeS32(d.OffTargetPos, C.int32_t(actual))
			output.writeS32(d.OffTargetVel, C.int32_t(0))
			d.currentTargetPosition.Store(actual)
		}

	} else {
		// Not yet in Operation Enabled
		// FIX 1: DO NOT force 0x000F. Let cia402NextControlword safely step through 0x06 -> 0x07 -> 0x0F.
		if d.IsJogEnabled() && (status&0x0008) == 0 {
			cw = d.Driver.JogControlword(cw)
		}

		// FIX: When shutdown or multi-turn reset is in progress, ALWAYS write
		// CW=0x0006 (Shutdown) — even in the not-yet-opEnabled branch.
		//
		// WITHOUT THIS FIX the drive loops:
		//   1. Op Enabled (0x0027) + CW=0x0006 → Ready To Switch On (0x0021)
		//   2. cia402NextControlword(0x0021) returns CW=0x0007 (Switch On)
		//   3. This branch writes CW=0x0007 → drive goes to Switched On (0x0023)
		//   4. cia402NextControlword(0x0023) returns CW=0x000F (Enable Operation)
		//   5. This branch writes CW=0x000F → drive goes back to Op Enabled (0x0027)
		//   6. Loop repeats — drive never stays at Ready To Switch On (0x0021)
		//
		// The StopPDOCyclic C tight-loop avoids this by always writing 0x0006
		// directly. Here we must do the same for the Go-level 1ms ticker.
		if d.pdoShutdownActive.Load() || d.pdoMTResetActive.Load() || d.pdoForcedServoCycleActive.Load() {
			// A requested fault reset must still reach the drive while
			// the servo is held off (e.g. a clamped table through Reset).
			output.writeU16(d.OffControlWord, C.uint16_t(heldOffControlword(status, doFaultReset, d.Driver)))
		} else {
			output.writeU16(d.OffControlWord, C.uint16_t(cw))
		}

		if d.IsJogEnabled() {
			// Maintain Mode 3 and velocity during transition
			op := int8(d.desiredOpMode.Load())
			if op == 0 {
				op = 3
			}
			output.writeS8(d.OffOpMode, C.int8_t(op))
			vel := d.desiredTargetVelocity.Load()
			output.writeS32(d.OffTargetVel, C.int32_t(vel))

			actual := d.PDOPos.Load()
			output.writeS32(d.OffTargetPos, C.int32_t(actual))
			d.currentTargetPosition.Store(actual)

		} else if d.IsPosEnabled() {
			// FIX 2: Maintain Mode 1 and GOAL position during transition!
			// Do NOT feed 'actual' here, or the Nidec will see a massive jump the millisecond it enables.
			// bit4 is never raised in this branch, so a relative value
			// written here cannot start a move.
			goal, _ := d.loadPPTarget()
			output.writeS8(d.OffOpMode, C.int8_t(1))
			output.writeS32(d.OffTargetPos, C.int32_t(goal))
			output.writeS32(d.OffTargetVel, C.int32_t(0))
			d.currentTargetPosition.Store(goal)

		} else {
			// Standby — drive not yet in Operation Enabled.
			// Use per-device StandbyOpMode for the same reason as above.
			output.writeS8(d.OffOpMode, C.int8_t(d.Driver.StandbyOpMode()))
			output.writeS32(d.OffTargetVel, C.int32_t(0))
			actual := d.PDOPos.Load()
			output.writeS32(d.OffTargetPos, C.int32_t(actual))
			d.currentTargetPosition.Store(actual)
		}
	}

	// ── Digital outputs ───────────────────────────────────
	if d.PdoDigOutReady {
		mask := d.desiredDigOutMask.Load()
		val := d.desiredDigOutVal.Load()
		if d.OffDigOutMask != 0 {
			output.writeU32(d.OffDigOutMask, C.uint32_t(mask))
		}
		if d.OffDigOutVal != 0 {
			output.writeU32(d.OffDigOutVal, C.uint32_t(val))
		}
	}
}

// startNativePDOTestLocked is intentionally not a motion controller.
// It is reached only through the dedicated command-line diagnostic path,
// with admission still closed and no frontend, ECS or motion listeners.
// The native pthread owns every active-master call until pthread_join.
func startNativePDOTestLocked(devices []*MasterDevice) error {
	return startNativePDOThreadLocked(devices, false)
}

func startNativePDOThreadLocked(devices []*MasterDevice, live bool) error {
	test := C.pdo_native_test_create(devices[0].Master, C.uint(len(devices)))
	if test == nil {
		return errors.New("native test allocation failed or too many axes")
	}
	for i, d := range devices {
		if !d.PdoRxReady || !d.PdoStatusReady || d.SlaveConfig == nil {
			C.pdo_native_test_destroy(test)
			return fmt.Errorf("native test axis %s missing required PDO mapping", d.Name)
		}
		var present uint32
		if d.PdoDigOutReady {
			if d.OffDigOutMask != 0 {
				present |= 1
			}
			if d.OffDigOutVal != 0 {
				present |= 2
			}
		}
		axis := C.PdoNativeTestAxis{
			domain:          d.Domain,
			slave:           d.SlaveConfig,
			pd:              d.DomainPD,
			feedback:        pdoFeedbackLayout(d),
			cw_offset:       d.OffControlWord,
			velocity_offset: d.OffTargetVel,
			mode_offset:     d.OffOpMode,
			standby_mode:    C.int8_t(d.Driver.StandbyOpMode()),
			do_mask_offset:  d.OffDigOutMask,
			do_value_offset: d.OffDigOutVal,
			do_mask:         C.uint32_t(d.desiredDigOutMask.Load()),
			do_value:        C.uint32_t(d.desiredDigOutVal.Load()),
			do_present:      C.uint32_t(present),
			position_offset: d.OffTargetPos,
			slave_position: C.uint(d.Position),
			velocity_request: d.PdoVelSdoReq,
		}
		if rc := C.pdo_native_test_set_axis(test, C.uint(i), axis); rc != 0 {
			C.pdo_native_test_destroy(test)
			return fmt.Errorf("native test axis %s configuration failed: errno=%d", d.Name, int(rc))
		}
	}
	// Unlike the production path, NO native SDO transactions are allowed
	// while the test owns the bus, including read-only mailbox calls.
	nativeMasterAccess.seal()
	if !nativeMasterAccess.idle() {
		C.pdo_native_test_destroy(test)
		return errors.New("native test cannot start with native SDO access in flight")
	}
	if live {
		if rc := C.pdo_native_live_enable(test); rc != 0 { C.pdo_native_test_destroy(test); return fmt.Errorf("native live enable: errno=%d", int(rc)) }
	}
	if rc := C.pdo_native_test_start(test); rc != 0 {
		C.pdo_native_test_destroy(test)
		return fmt.Errorf("native test pthread SCHED_FIFO/80 start failed: errno=%d", int(rc))
	}
	master := devices[0].Master
	run := &pdoRun{
		devices:      devices,
		stop:         make(chan struct{}),
		done:         make(chan struct{}),
		nativeReady:  make(chan struct{}),
		nativeFailed: make(chan error, 1),
		release: func() {
			// Only lifecycle owner calls this, after successful join.
            if live {
                nativeLiveHandleMu.Lock()
                defer nativeLiveHandleMu.Unlock()
                nativeLiveHandle = nil
            }
            C.pdo_native_test_destroy(test)
			C.ecrt_master_deactivate(master)
			C.ecrt_release_master(master)
		},
	}
	pdoLifecycle.run = run
	pdoActive.Store(true)
    if live {
        nativeLiveHandleMu.Lock()
        nativeLiveHandle = test
        nativeLiveDevice = devices[0]
        nativeLiveActive.Store(true)
        nativeLiveHandleMu.Unlock()
        logger.Warn("[PDO-NATIVE-LIVE] experimental A6 transport, independent SCHED_FIFO/80 bus; motion requires fresh Go commands")
        startPDOWatchdog()
        go observeNativePDOLive(test, run)
        return nil
    }
    logger.Info("[PDO-NATIVE] independent pthread started: SCHED_FIFO/80, period=1ms, controlword=0x0000, no motion admission")
	go observeNativePDOTest(test, run)
	return nil
}

// Reads value-only snapshots, not live PDO memory. A stalled/GC-paused
// observer cannot hold up the native bus worker.
func observeNativePDOTest(test *C.PdoNativeTest, run *pdoRun) {
	ticker := time.NewTicker(10 * time.Millisecond)
	defer ticker.Stop()
	lastReport := time.Now()
	var previous, current C.PdoNativeTestStats
	var ready bool
	var lastCycles uint64
	notifyFailure := func(err error) {
		select {
		case run.nativeFailed <- err:
		default:
		}
	}
	lastProgress := time.Now()
	stalledReported := false

	report := func(final bool) {
		cycles := uint64(current.cycles - previous.cycles)
		// Use native monotonic interval sums, not a potentially delayed
		// Go reporting tick, to measure the actual native cycle rate.
		intervals := cycles
		if previous.cycles == 0 && intervals > 0 {
			intervals--
		}
		intervalNS := uint64(current.interval_sum_ns - previous.interval_sum_ns)
		rate := float64(0)
		if intervalNS > 0 {
			rate = float64(intervals) * 1e9 / float64(intervalNS)
		}
		avgExec := float64(0)
		if cycles > 0 {
			avgExec = float64(current.execution_sum_ns-previous.execution_sum_ns) / float64(cycles) / 1000
		}
		logger.Info(fmt.Sprintf("[PDO-NATIVE-TIMING] final=%v cycles=%d total=%d rate=%.1fHz lifetime_interval_us(min/max)=%.1f/%.1f execution_us(avg/lifetime_max)=%.1f/%.1f skipped=%d late=%d overrun=%d ready=%v",
			final, cycles, uint64(current.cycles), rate,
			float64(current.interval_min_ns)/1000, float64(current.interval_max_ns)/1000,
			avgExec, float64(current.execution_max_ns)/1000, uint64(current.skipped-previous.skipped),
			uint64(current.late-previous.late), uint64(current.overrun-previous.overrun), current.ready != 0))
		for i, d := range run.devices {
			a, b := current.axes[i], previous.axes[i]
			logger.Info(fmt.Sprintf("[PDO-NATIVE-WKC] axis=%s complete=%d incomplete=%d zero=%d unknown=%d op=%v sw=0x%04X ec=0x%04X feedback_valid=0x%02X",
				d.Name, uint64(a.complete-b.complete), uint64(a.incomplete-b.incomplete),
				uint64(a.zero-b.zero), uint64(a.unknown-b.unknown), a.operational != 0,
				uint16(a.feedback.status), uint16(a.feedback.error_code), uint32(a.feedback.valid)))
		}
		previous = current
		lastReport = time.Now()
	}

	finish := func(requested bool) {
		if requested {
			C.pdo_native_test_request_stop(test)
		}
		// No other goroutine accesses test after this observer exits. If join
		// fails, never close done: Phase 3B.2.2A will forbid master release.
		if rc := C.pdo_native_test_join(test); rc != 0 {
			err := fmt.Errorf("native worker join failed: errno=%d; master not safe to release", int(rc))
			logger.Error("[PDO-NATIVE] ", err)
			notifyFailure(err)
			return
		}
		if C.pdo_native_test_snapshot(test, &current) == 0 {
			report(true)
			if current.safe_at_stop != 0 && current.error == 0 {
				logger.Info("[PDO-NATIVE] final fresh servo-off/fault feedback confirmed")
			} else {
				logger.Error(fmt.Sprintf("[PDO-NATIVE] stop without final safe feedback confirmation: errno=%d", int(current.error)))
			}
		}
		close(run.done) // join proved the pthread can no longer touch master
		if !requested {
			notifyFailure(errors.New("native worker exited unexpectedly; diagnostic stopped"))
		}
	}

	for {
		select {
		case <-run.stop:
			finish(true)
			return
		case <-ticker.C:
			if C.pdo_native_test_finished(test) != 0 {
				finish(false)
				return
			}
			if C.pdo_native_test_snapshot(test, &current) != 0 {
				// A busy snapshot is not a failed bus exchange. Report only
				// sustained lack of progress, and let the lifecycle stop it.
				if !stalledReported && time.Since(lastProgress) > time.Second {
					stalledReported = true
					notifyFailure(errors.New("native worker snapshots unavailable for >1s"))
				}
				continue
			}
			if uint64(current.cycles) != lastCycles {
				lastCycles = uint64(current.cycles)
				lastProgress = time.Now()
				lastPDOTickNanos.Store(lastProgress.UnixNano())
			} else if !stalledReported && time.Since(lastProgress) > time.Second {
				stalledReported = true
				notifyFailure(errors.New("native worker cycle counter stopped for >1s"))
			}
			if !ready && current.ready != 0 {
				ready = true
				close(run.nativeReady)
			}
			if time.Since(lastReport) >= 5*time.Second {
				report(false)
			}
		}
	}
}

// The live path is deliberately opt-in and process-scoped. A latched
// transport failure cannot be reset by a UI command or a new Go producer.
var (
    nativeLiveActive atomic.Bool
    nativeLiveInhibited atomic.Bool
    nativeLiveHandleMu sync.RWMutex
    nativeLiveHandle *C.PdoNativeTest
    nativeLiveDevice *MasterDevice
    nativeLiveSDOMu sync.Mutex
    nativeLiveSDOSequence uint64
)

const (
    nativeLiveFeedbackMaxAge = 10*time.Millisecond
    nativeLiveProducerTimeout = 20*time.Millisecond
    nativeLiveSDOVelocity = 1
    nativeLiveSDOMTSelect = 2
    nativeLiveSDOMTTrigger = 3
)

const nativeLiveInhibitAlarm = "PDO transport inhibited — restart application required; motion remains blocked"

var errNativeLiveInhibited = errors.New(nativeLiveInhibitAlarm)

func nativeLiveTransportInhibited() bool {
    return nativeLiveActive.Load() && nativeLiveInhibited.Load()
}

func nativeLiveCommandFresh(now, source int64) bool {
    return source > 0 && now >= source && now-source <= int64(nativeLiveFeedbackMaxAge)
}

func nativeLiveFail(test *C.PdoNativeTest, d *MasterDevice, reason string) {
    // Set the C latch first; no previously queued command may resume.
    C.pdo_native_live_inhibit(test)
    first := nativeLiveInhibited.CompareAndSwap(false,true)
    if first {
        channels.TriggerEmergency()
        d.EnableJogPDO(false)
        d.EnablePosPDO(false)
        d.desiredTargetVelocity.Store(0)
        d.ppSetpointPending.Store(false)
    }
    d.pdoInputsValid.Store(false)
    d.pdoWKCLastState.Store(wcZero)
    d.pdoLastCompleteNanos.Store(0)
    d.nativePDOOperational.Store(false)
    if first {
        // The C latch and invalidation precede any potentially slow reporting.
        statusnotifier.Alarm(nativeLiveInhibitAlarm)
        logger.Error("[PDO-NATIVE-LIVE] inhibited: ",reason,"; restart required; never auto-resume motion")
    }
}

// An SDO request is a value-only mailbox message; no Go goroutine ever
// accesses the active master, domain or request object in native-live mode.
func nativeLiveWriteSDO(d *MasterDevice, kind uint32, value uint32) error {
    nativeLiveSDOMu.Lock()
    defer nativeLiveSDOMu.Unlock()
    nativeLiveSDOSequence++
    seq := C.uint64_t(nativeLiveSDOSequence)
    deadline := time.Now().Add(2200*time.Millisecond)
    submitted := false
    for time.Now().Before(deadline) {
        nativeLiveHandleMu.RLock()
        test := nativeLiveHandle
        // Inhibition forbids new requests, but an already submitted request
        // may retrieve its terminal error from the C mailbox.
        if test == nil || d != nativeLiveDevice || (!submitted && nativeLiveInhibited.Load()) {
            nativeLiveHandleMu.RUnlock()
            return errors.New("native-live mailbox unavailable/inhibited")
        }
        var rc int
        if !submitted {
            rc = int(C.pdo_native_live_sdo_submit(test,seq,0,C.uint(kind),C.uint32_t(value)))
            if rc == 0 { submitted = true }
            if rc != 0 && rc != int(syscall.EBUSY) {
                if rc != int(syscall.ECANCELED) { C.pdo_native_live_inhibit(test) }
                nativeLiveHandleMu.RUnlock()
                return fmt.Errorf("native-live mailbox submit errno=%d",rc)
            }
        } else {
            rc = int(C.pdo_native_live_sdo_result(test,seq))
            if rc == 1 {
                nativeLiveHandleMu.RUnlock()
                if nativeLiveInhibited.Load() { return errors.New("native-live mailbox inhibited after acknowledgement") }
                return nil
            }
            if rc < 0 {
                if rc != -int(syscall.ECANCELED) { C.pdo_native_live_inhibit(test) }
                nativeLiveHandleMu.RUnlock()
                return fmt.Errorf("native-live mailbox result kind=%d errno=%d (%v) last_sw=0x%04X last_error=0x%04X",
                    kind,-rc,syscall.Errno(-rc),uint16(d.PDOStatus.Load()),uint16(d.PDOErr.Load()))
            }
        }
        nativeLiveHandleMu.RUnlock()
        time.Sleep(2*time.Millisecond)
    }
    nativeLiveHandleMu.RLock()
    if nativeLiveHandle != nil { C.pdo_native_live_inhibit(nativeLiveHandle) }
    nativeLiveHandleMu.RUnlock()
    return errors.New("native-live mailbox timed out")
}

// nativeLiveReportDue controls diagnostic emission only. The native bus cadence,
// stale-feedback checks and motion admission never depend on this interval.
// Preserve 5-second startup/detailed/abnormal reports, then use 30-second
// healthy summaries at INFO. Final shutdown reports bypass this policy.
func nativeLiveReportDue(elapsed time.Duration, detailed, ready, reportedReady, abnormal bool) bool {
	if elapsed < 5*time.Second {
		return false
	}
	return detailed || !ready || !reportedReady || abnormal || elapsed >= 30*time.Second
}

// Only the native thread owns live process data. The producer advances
// the existing PP latch counter once per consumed command, not once per
// scheduler wake. No queue of old commands can accumulate.
func observeNativePDOLive(test *C.PdoNativeTest, run *pdoRun) {
    d := run.devices[0]
    ticker := time.NewTicker(500*time.Microsecond)
    defer ticker.Stop()
    diagnostics := &pdoLiveDiagnostics{queue: make(chan func(), 64)}
    logsDone := make(chan struct{})
    go func() {
        defer close(logsDone)
        for fn := range diagnostics.queue { fn() }
    }()
    logsClosed := false
    closeLogs := func() {
        if !logsClosed {
            close(diagnostics.queue)
            logsClosed = true
        }
    }
    defer closeLogs()
    var current, previous C.PdoNativeTestStats
    var pending C.PdoNativeLiveBatch
    var sequence, lastCycle uint64
    var pendingValid, started, ready bool
    var latch int
    // Observer counters describe Go/C handover, not missed bus exchanges.
    // Collect locally and emit with the rate-controlled diagnostic summary.
    // Keep complete interval counts, not sampled/dropped measurements.
    reportedReady := false
    var snapshotBusy, staleSnapshots, ackWaitPolls, submitBusy uint64
    var maxFeedbackAge, maxAckWait time.Duration
    var maxLoopGap, maxFeedbackWork, maxBuild, maxSubmitAge time.Duration
    var lastLoop time.Time
    var submittedAt time.Time
    lastProgress, lastReport := time.Now(), time.Now()
    report := func(final bool) {
        {
            current, previous := current, previous
            sequence, snapshotBusy, staleSnapshots, ackWaitPolls, submitBusy := sequence, snapshotBusy, staleSnapshots, ackWaitPolls, submitBusy
            maxFeedbackAge, maxAckWait := maxFeedbackAge, maxAckWait
            maxLoopGap, maxFeedbackWork, maxBuild, maxSubmitAge := maxLoopGap, maxFeedbackWork, maxBuild, maxSubmitAge
            dropped := diagnostics.dropped
            logged := func() {
                a,b := current.axes[0],previous.axes[0]
                logger.Info(fmt.Sprintf("[PDO-NATIVE-LIVE] final=%v cycles=%d total=%d complete=%d incomplete=%d zero=%d skipped=%d late=%d overrun=%d max_interval_us=%.1f consumed=%d inhibit=%d reason=%d sw=0x%04X",
                    final,uint64(current.cycles-previous.cycles),uint64(current.cycles),uint64(a.complete-b.complete),uint64(a.incomplete-b.incomplete),uint64(a.zero-b.zero),uint64(current.skipped-previous.skipped),uint64(current.late-previous.late),uint64(current.overrun-previous.overrun),float64(current.interval_max_ns)/1000,uint64(current.applied_sequence),int(current.inhibited),int(current.inhibit_reason),uint16(a.feedback.status)))
                logger.Info(fmt.Sprintf("[PDO-NATIVE-HANDOVER] final=%v submitted=%d consumed=%d snapshot_busy=%d stale_snapshot_polls=%d ack_wait_polls=%d submit_busy=%d lifetime_feedback_age_max_us=%.1f lifetime_consumption_wait_max_us=%.1f",
                    final,sequence,uint64(current.applied_sequence),snapshotBusy,staleSnapshots,ackWaitPolls,submitBusy,
                    float64(maxFeedbackAge)/float64(time.Microsecond),float64(maxAckWait)/float64(time.Microsecond)))
                logger.Info(fmt.Sprintf("[PDO-NATIVE-PRODUCER] final=%v max_loop_gap_us=%.1f max_feedback_work_us=%.1f max_build_us=%.1f max_submit_age_us=%.1f diagnostics_dropped=%d lease_source_ns=%d lease_observed_ns=%d lease_sequence=%d lease_cycle=%d",
                    final,float64(maxLoopGap)/1000,float64(maxFeedbackWork)/1000,float64(maxBuild)/1000,float64(maxSubmitAge)/1000,dropped,
                    uint64(current.inhibit_lease_source_ns),uint64(current.inhibit_lease_observed_ns),uint64(current.inhibit_lease_sequence),uint64(current.inhibit_lease_cycle)))
            }
            if final { logged() } else { diagnostics.emit(logged) }
        }
        snapshotBusy,staleSnapshots,ackWaitPolls,submitBusy=0,0,0,0
        previous=current
        lastReport=time.Now()
    }
    finish := func(requested bool) {
        if requested {
            C.pdo_native_test_request_stop(test)
        } else {
            nativeLiveFail(test,d,"native thread exited unexpectedly")
        }
        if rc:=C.pdo_native_test_join(test); rc!=0 {
            logger.Error("[PDO-NATIVE-LIVE] join failed; master release forbidden, errno=",int(rc))
            return
        }
        // Native worker has stopped. Give queued diagnostic messages a bounded
        // chance to finish before the final report; never wait while cycling.
        closeLogs()
        select {
        case <-logsDone:
        case <-time.After(100*time.Millisecond):
        }
        if C.pdo_native_test_snapshot(test,&current)==0 {
            report(true)
            if current.safe_at_stop!=0 && current.error==0 {
                logger.Info("[PDO-NATIVE-LIVE] final fresh servo-off/fault confirmed")
                if current.inhibited!=0 {
                    logger.Warn("[PDO-NATIVE-LIVE] shutdown completed with transport inhibit reason=",int(current.inhibit_reason))
                } else if requested {
                    logger.Info("[PDO-NATIVE-LIVE] intentional shutdown completed without transport inhibit")
                }
            } else {
                logger.Error("[PDO-NATIVE-LIVE] final safe feedback not confirmed errno=",int(current.error))
            }
        }
        d.pdoInputsValid.Store(false)
        d.pdoWKCLastState.Store(wcZero)
        d.pdoLastCompleteNanos.Store(0)
        d.nativePDOOperational.Store(false)
        close(run.done)
    }
    for {
        select {
        case <-run.stop:
            finish(true); return
        case <-ticker.C:
        }
        loopAt := time.Now()
        if !lastLoop.IsZero() && loopAt.Sub(lastLoop)>maxLoopGap { maxLoopGap=loopAt.Sub(lastLoop) }
        lastLoop=loopAt
        if C.pdo_native_test_finished(test)!=0 { finish(false); return }
        if C.pdo_native_test_snapshot(test,&current)!=0 {
            snapshotBusy++
            if started && time.Since(lastProgress)>nativeLiveProducerTimeout { nativeLiveFail(test,d,"feedback snapshots stalled") }
            continue
        }
        if current.inhibited!=0 && !nativeLiveInhibited.Load() {
            nativeLiveFail(test,d,fmt.Sprintf("C interlock reason=%d lease_source_ns=%d lease_observed_ns=%d lease_sequence=%d lease_cycle=%d max_loop_gap_us=%.1f",
                int(current.inhibit_reason),uint64(current.inhibit_lease_source_ns),uint64(current.inhibit_lease_observed_ns),
                uint64(current.inhibit_lease_sequence),uint64(current.inhibit_lease_cycle),float64(maxLoopGap)/1000))
        }
        // Retain the startup window and the first ready window at five
        // seconds. Abnormal bus/feedback counters are also reported at the
        // original cadence; immediate inhibit/error paths above are unchanged.
        if elapsed := time.Since(lastReport); elapsed >= 5*time.Second {
            a, b := current.axes[0], previous.axes[0]
            abnormal := current.inhibited != 0 || a.incomplete != b.incomplete ||
                a.zero != b.zero || current.skipped != previous.skipped ||
                current.late != previous.late || current.overrun != previous.overrun ||
                staleSnapshots != 0
            if nativeLiveReportDue(elapsed, logger.DebugEnabled(), ready, reportedReady, abnormal) {
                report(false)
                reportedReady = ready
            }
        }
        // A latched inhibit prevents motion/feedback publication, but the
        // physical bus worker may still be cycling. Observe its heartbeat
        // independently, using only a fresh snapshot and a changed cycle ID.
        if !nativeLiveInhibited.Load() && started && time.Since(lastProgress)>nativeLiveProducerTimeout { nativeLiveFail(test,d,"native feedback progress timeout"); continue }
        // Capture the wall-time bridge before the monotonic read. Any
        // scheduling delay makes the translated sample older, never newer.
        observedAt:=time.Now()
        now:=int64(C.pdo3b_monotonic_ns())
        age:=time.Duration(now-int64(current.sample_ns))
        if now>=0 && current.sample_ns!=0 && age>=0 && age>maxFeedbackAge {
            maxFeedbackAge=age
        }
        if now<0 || current.sample_ns==0 || age<0 || age>nativeLiveFeedbackMaxAge {
            staleSnapshots++
            d.pdoInputsValid.Store(false)
            d.pdoWKCLastState.Store(wcZero)
            d.pdoLastCompleteNanos.Store(0)
            if !nativeLiveInhibited.Load() && started && time.Since(lastProgress)>nativeLiveProducerTimeout { nativeLiveFail(test,d,"native feedback expired") }
            continue
        }
        feedbackAt := time.Now()
        a := current.axes[0]
        if uint64(current.cycles)!=lastCycle {
            lastCycle=uint64(current.cycles)
            lastProgress=time.Now()
            lastPDOTickNanos.Store(lastProgress.UnixNano())
            // Never make inhibited feedback usable or re-arm motion simply
            // because the bus thread is still alive.
            if nativeLiveInhibited.Load() { continue }
            d.nativePDOOperational.Store(a.operational!=0)
            if a.operational!=0 && int(a.wc_state)==wcComplete && uint32(a.feedback.valid)&31==31 {
                status:=uint16(a.feedback.status)
                d.PDOStatus.Store(uint32(status))
                d.PDOPos.Store(int32(a.feedback.position))
                d.updateLogicalPositionWithDiagnostics(int32(a.feedback.position), diagnostics)
                d.PDODI.Store(uint32(a.feedback.digital_inputs))
                d.PDOOpModeDisplay.Store(int32(a.feedback.mode))
                if status&8!=0 { d.PDOErr.Store(uint32(a.feedback.error_code)) } else { d.PDOErr.Store(0) }
                d.notePDOWorkingCounterAt(wcComplete,lastProgress.UnixNano(),observedAt.UnixNano()-int64(age))
            } else {
                // COMPLETE WKC alone is insufficient if OP or the
                // registered feedback validity mask is missing.
                wc:=int(a.wc_state)
                if wc==wcComplete { wc=wcZero }
                d.notePDOWorkingCounter(wc)
                d.pdoInputsValid.Store(false)
                d.pdoWKCLastState.Store(wcZero)
                d.pdoLastCompleteNanos.Store(0)
                if started { nativeLiveFail(test,d,"incomplete native feedback") }
                continue
            }
        }
        if work:=time.Since(feedbackAt); work>maxFeedbackWork { maxFeedbackWork=work }
        if nativeLiveInhibited.Load() { continue }
        if !ready && current.ready!=0 { ready=true; close(run.nativeReady) }
        if !ready || current.ready==0 { continue }
        if uint64(current.applied_sequence)!=sequence {
            ackWaitPolls++
            continue
        }
        if !submittedAt.IsZero() {
            if wait:=time.Since(submittedAt); wait>maxAckWait { maxAckWait=wait }
            submittedAt=time.Time{}
        }
        if !pendingValid {
            pending=C.PdoNativeLiveBatch{}
            pending.sequence=C.uint64_t(sequence+1)
            pending.source_cycle=current.cycles
            pending.source_ns=current.sample_ns
            pending.source_status[0]=a.feedback.status
            moving:=d.IsJogEnabled() || d.IsPosEnabled()
            output:=pdoOutputWriter{batched:true,frameOnly:true,diagnostics:diagnostics}
            buildAt:=time.Now()
            buildPDOOutputs(d,uint16(a.feedback.status),&latch,&output)
            if work:=time.Since(buildAt); work>maxBuild { maxBuild=work }
            if output.overflow || output.frame.count==0 { nativeLiveFail(test,d,"invalid or overflowing command frame"); continue }
            if moving || d.IsJogEnabled() || d.IsPosEnabled() { pending.moving_mask=1 }
            pending.frames[0]=output.frame
            pendingValid=true
        }
        // If a command cannot be handed over promptly, never regenerate
        // its timestamp or silently skip its PP handshake.
        // A newly latched emergency must not publish a queued move. The
        // normal latch recovery is unchanged when no command was queued.
        if channels.EmergencyActive() && pending.moving_mask!=0 {
            // Replace the not-yet-submitted command with the emergency
            // output on the very same sequence.
            output:=pdoOutputWriter{batched:true,frameOnly:true,diagnostics:diagnostics}
            buildAt:=time.Now()
            buildPDOOutputs(d,uint16(a.feedback.status),&latch,&output)
            if work:=time.Since(buildAt); work>maxBuild { maxBuild=work }
            if output.overflow || output.frame.count==0 { nativeLiveFail(test,d,"invalid emergency frame"); continue }
            pending.frames[0]=output.frame
            pending.source_status[0]=a.feedback.status
            pending.moving_mask=0
        }
        // Re-read monotonic time AFTER output construction, including emergency
        // replacement. Never refresh an old command's original sample timestamp.
        submitNow:=int64(C.pdo3b_monotonic_ns())
        source:=int64(pending.source_ns)
        if source>0 && submitNow>=source {
            if age:=time.Duration(submitNow-source); age>maxSubmitAge { maxSubmitAge=age }
        }
        if !nativeLiveCommandFresh(submitNow,source) {
            nativeLiveFail(test,d,"command expired before handover"); continue
        }
        rc:=int(C.pdo_native_live_submit(test,pending))
        if rc==int(syscall.EBUSY) { submitBusy++; continue }
        if rc!=0 { nativeLiveFail(test,d,fmt.Sprintf("command submit errno=%d",rc)); continue }
        sequence++
        submittedAt=time.Now()
        pendingValid=false
        started=true
    }
}

// NativePDOTestFailure is used only by the CLI diagnostic. Normal
// application startup never needs a native failure channel.
func NativePDOTestFailure() <-chan error {
	pdoCyclicMu.Lock()
	defer pdoCyclicMu.Unlock()
	if pdoLifecycle.run == nil {
		return nil
	}
	return pdoLifecycle.run.nativeFailed
}

// ============================================================
// StartPDOCyclic — Phase 4 multi-device implementation.
//
// The 1ms goroutine now iterates ALL devices on each tick:
//
//	ecrt_master_receive()         — once per master
//	for each device:
//	  ecrt_domain_process()       — per domain
//	  read TxPDO                  — per device
//	  run CiA-402 state machine   — per device, using d.Driver
//	  write RxPDO                 — per device
//	  ecrt_domain_queue()         — per domain
//	ecrt_master_send()            — once per master
//
// All slaves on the bus are updated in the same 1ms window.
// ============================================================
func StartPDOCyclic(devices []*MasterDevice) error {
	pdoCyclicMu.Lock()
	defer pdoCyclicMu.Unlock()
	return startPDOCyclicLocked(devices)
}

func startPDOCyclicLocked(devices []*MasterDevice) error {
	return startPDOCyclicModeLocked(devices, false)
}

func startPDOCyclicModeLocked(devices []*MasterDevice, nativeTest bool) error {
	if pdoLifecycle.retired {
		return errors.New("StartPDOCyclic: master retired; process restart required")
	}
	if len(devices) == 0 {
		return errors.New("StartPDOCyclic: no devices")
	}

	// All devices share the same master handle (single IgH master).
	if devices[0] == nil || devices[0].Master == nil {
		return errors.New("StartPDOCyclic: nil device or master")
	}
	master := devices[0].Master

	// Validate all devices are ready.
	for _, d := range devices {
		if d == nil || d.Master != master {
			return errors.New("StartPDOCyclic: nil device or mixed master handles")
		}
		if !d.PdoReady || d.Domain == nil {
			return fmt.Errorf("StartPDOCyclic: device %q PDO not configured — call SetupPDOPosition first", d.Name)
		}
		if d.Driver == nil {
			return fmt.Errorf("StartPDOCyclic: device %q has no Driver — check InitMaster", d.Name)
		}
	}

	if run := pdoLifecycle.run; run != nil {
		if len(run.devices) == len(devices) {
			same := true
			for i, d := range devices {
				if run.devices[i] != d {
					same = false
					break
				}
			}
			if same {
				return nil
			}
		}
		return errors.New("StartPDOCyclic: another PDO session already owns the master")
	}
	// Snapshot membership once; callers cannot mutate the slice used by
	// the worker or shutdown, and no ownership change occurs in the loop.
	devices = append([]*MasterDevice(nil), devices...)

	live := !nativeTest && os.Getenv("JAMUN_PDO_WORKER") == "native-live"
    if live {
        d := devices[0]
        if len(devices) != 1 || d.Device.DriveType != "a6_minas" ||
            d.Position < 0 || d.Position >= int(C.MAX_SLAVES) ||
            !d.PdoRxReady || !d.PdoStatusReady || !d.PdoJogReady ||
            !d.PdoErrorReady || !d.PdoDIReady || !d.PdoOpModeDisplayReady ||
            !d.MTSdoReady || !d.PdoVelSdoReady || d.PdoVelSdoReq == nil {
            return errors.New("native-live requires one A6 axis with complete PDO mapping and both mailbox requests")
        }
    }

    // ── Pre-flight: verify slaves are responding ─────────────────────────
	// CGo cannot access the link_up bitfield — slaves_responding == 0
	// already implies the link is down.
	var masterState C.ec_master_state_t
	C.ecrt_master_state(master, &masterState)
	if int(masterState.slaves_responding) < len(devices) {
		return fmt.Errorf("StartPDOCyclic: pre-flight failed — %d slaves responding, %d configured", uint(masterState.slaves_responding), len(devices))
	}
	logger.Info(fmt.Sprintf("[PDO] Pre-flight OK — %d slave(s) responding",
		uint(masterState.slaves_responding)))

	// ── Activate master (single call for all slaves) ─────────────────────
	if C.ecrt_master_activate(master) != 0 {
		// Activation may have partially changed native state. The startup
		// reservation owner performs cleanup; never reuse it in this process.
		pdoLifecycle.retired = true
		nativeMasterAccess.seal()
		return errors.New("StartPDOCyclic: ecrt_master_activate failed")
	}

	// ── Get domain process-data pointer for each device ──────────────────
	for _, d := range devices {
		pd := C.ecrt_domain_data(d.Domain)
		if pd == nil {
			pdoLifecycle.retired = true
			nativeMasterAccess.seal()
			return fmt.Errorf("StartPDOCyclic: ecrt_domain_data returned nil for device %q", d.Name)
		}
		d.DomainPD = (*C.uint8_t)(pd)
		logger.Info(fmt.Sprintf("[PDO] Domain data mapped for %s", d.Name))
		// Absolute mode 4: the logical position re-seeds from the first
		// real 0x6064 sample of this cyclic run. Safe because the angle is
		// always derived modulo one table revolution from the home count.
		d.resetLogicalPosition()
	}

	if nativeTest {
		return startNativePDOTestLocked(devices)
	}
	if live { return startNativePDOThreadLocked(devices, true) }

	// Select once per session. The map is immutable while this run owns it.
	batchedIO := pdoBatchedIO(os.Getenv("JAMUN_PDO_IO"))
	var feedbackLayouts []C.PdoFeedbackLayout
	if batchedIO {
		feedbackLayouts = make([]C.PdoFeedbackLayout, len(devices))
		for i, d := range devices {
			feedbackLayouts[i] = pdoFeedbackLayout(d)
		}
		logger.Info("[PDO-IO] mode=batched (synchronous Go-owned frames)")
	} else {
		logger.Info("[PDO-IO] mode=direct")
	}

	run := &pdoRun{
		devices: devices,
		stop:    make(chan struct{}),
		done:    make(chan struct{}),
		release: func() {
			C.ecrt_master_deactivate(master)
			C.ecrt_release_master(master)
		},
	}
	pdoLifecycle.run = run
	pdoActive.Store(true)
	logger.Info("[PDO-LIFECYCLE] master ownership transferred to cyclic session")
	startPDOWatchdog()

	// ── Per-device latch counters (Profile Position set-point handshake) ──
	// latchCounter tracks how many cycles bit4 has been held HIGH per device.
	// Must be per-device so two simultaneous PP moves on different axes don't
	// interfere with each other's set-point acknowledgement.
	latchCounters := make([]int, len(devices))

	// Allocate diagnostic buffers before entering the real-time loop.
	timing := newPDOTimingRecorder(len(devices))
	axisNames := make([]string, len(devices))
	for i, d := range devices {
		axisNames[i] = d.Name
	}
	go timing.report(axisNames, func(message string) { logger.Info(message) })

	go func() {
		// Done closes last, after timer/report channel cleanup. The worker
		// has no further native access once the owner receives done.
		defer close(run.done)
		defer close(timing.ready)
		runtime.LockOSThread()
		setRC := C.set_realtime_priority()
		var policy, priority C.int
		getRC := C.get_realtime_priority(&policy, &priority)
		if setRC != 0 || getRC != 0 || policy != C.SCHED_FIFO || priority != 80 {
			logger.Warn(fmt.Sprintf("[PDO-RT] scheduling verification failed: set_rc=%d get_rc=%d policy=%d priority=%d", int(setRC), int(getRC), int(policy), int(priority)))
		} else {
			logger.Info("[PDO-RT] scheduling verified: SCHED_FIFO priority=80")
		}
		logger.Info(fmt.Sprintf("[PDO] Cyclic task started — %d device(s), 1ms period", len(devices)))

		cycleTimer := newPDOCycleTimer(
			func(message string) { logger.Info(message) },
			func(message string) { go logger.Warn(message) },
		)
		defer cycleTimer.close()

		for {
			scheduledTick, running := cycleTimer.wait(run.stop)
			if !running {
				// ── Stop signal ───────────────────────────────────────────────
				// FIX (Bug 5): Each device gets its own full 2000ms deadline.
				//
				// The old code computed `deadline` once before the outer
				// `for _, d := range devices` loop and shared it across all drives.
				// With two drives, if device 0 took the full 2000ms to reach
				// Ready To Switch On, device 1 would enter its inner loop with
				// time.Now() already past deadline — it would read the statusword
				// once and break immediately, leaving it at Operation Enabled.
				// ecrt_release_master then fired onto an energised servo → Error 80
				// on device 1 every shutdown.
				//
				// Fix: compute a fresh deadline inside the per-device loop so every
				// drive always gets its own full 2000ms window regardless of how
				// long the previous device took.
				//
				// FIX (Bug 9): All domains processed every 1ms tick in shutdown loop.
				//
				// The old code processed only d.Domain inside the tight loop.
				// On a 2-drive bus, device 1's domain received no
				// ecrt_domain_process/ecrt_domain_queue calls while device 0 was
				// being walked to safe state. If device 1 had a sync manager
				// watchdog configured, the missing frames would trip the watchdog
				// and fault the drive — turning a clean shutdown into a fault
				// recovery situation.
				//
				// Fix: process ALL domains on every tick. Drives already at a safe
				// PDS state simply receive CW=0x0006 again (idempotent in
				// Ready To Switch On — harmless).
				for _, d := range devices {
					if !d.PdoRxReady {
						continue
					}
					logger.Info("[PDO] Shutdown: walking", d.Name, "to Ready To Switch On...")
					// FIX (Bug 5): fresh deadline per device
					devDeadline := time.Now().Add(2000 * time.Millisecond)
					for time.Now().Before(devDeadline) {
						C.ecrt_master_receive(master)
						// FIX (Bug 9): process ALL domains every tick
						for _, other := range devices {
							if other.PdoRxReady {
								C.ecrt_domain_process(other.Domain)
								C.write_u16(other.DomainPD, other.OffControlWord, C.uint16_t(0x0006))
								C.ecrt_domain_queue(other.Domain)
							}
						}
						sw := uint16(C.read_u16(d.DomainPD, d.OffStatus))
						C.ecrt_master_send(master)
						if sw&0x006F == 0x0021 || sw&0x006F == 0x0040 {
							logger.Info("[PDO] Shutdown: " + d.Name + " reached safe PDS state before master release")
							break
						}
						time.Sleep(1 * time.Millisecond)
					}
				}
				return

			} else {
				// ── 1ms tick ──────────────────────────────────────────────────
				cycleStart := time.Now()
				cycleTimer.lastStart = cycleStart
				timing.begin(cycleStart, scheduledTick)
				// ── Receive: one call services ALL slaves ─────────────────
				C.ecrt_master_receive(master)
				receiveEnd := time.Now()

				// ── Per-device processing ─────────────────────────────────
				for idx, d := range devices {

					// SDO exclusive mode (per-device): a blocking SDO write is
					// in flight on THIS device (e.g. Delta multiturn reset).
					// Skip domain processing for this device only so the blocking
					// caller has exclusive mailbox access. Other devices continue
					// unaffected — previously the global flag paused ALL devices.
					if d.SDOExclusive.Load() {
						timing.exclusive(idx)
						continue
					}

					// Process this device's domain slice, then read its working
					// counter. The temporary domain state stays on the C stack.
					// Preserve the existing input-validity policy and ordering.
					wcState := int(C.pdo_process_domain_wc_state(d.Domain))
					timing.domain(idx, wcState)
					inputsOK := d.notePDOWorkingCounter(wcState)

					// ── Read TxPDO (drive → master) ───────────────────────
					motionInputsValid := inputsOK && d.pdoWKCSeenComplete.Load()
					var feedback C.PdoFeedbackFrame
					if batchedIO {
						var valid C.int
						if motionInputsValid {
							valid = 1
						}
						feedback = C.pdo_read_feedback(d.DomainPD, feedbackLayouts[idx], valid)
					}
					var status uint16
					if d.PdoStatusReady {
						if batchedIO {
							status = uint16(feedback.status)
						} else {
							status = uint16(C.read_u16(d.DomainPD, d.OffStatus))
						}
						d.PDOStatus.Store(uint32(status))
					}
					if d.PdoReady && motionInputsValid {
						pos := feedback.position
						if !batchedIO {
							pos = C.read_s32(d.DomainPD, d.OffPos)
						}
						d.PDOPos.Store(int32(pos))
						// Absolute mode 4: keep the continuous 64-bit position.
						// No-op for axes without an absolute_encoder block.
						d.updateLogicalPosition(int32(pos))
					}
					if d.PdoErrorReady {
						ec := feedback.error_code
						if !batchedIO {
							ec = C.read_u16(d.DomainPD, d.OffErrorCode)
						}
						// Only cache error code when drive is in Fault (bit3=1).
						// 0x603F is hardware-latching on A6 — never auto-clears.
						// Caching unconditionally would re-fire alarm 87 after reset.
						if status&0x0008 != 0 {
							d.PDOErr.Store(uint32(ec))
						} else {
							d.PDOErr.Store(0)
						}
					}
					if d.PdoDIReady && motionInputsValid {
						di := feedback.digital_inputs
						if !batchedIO {
							di = C.read_u32(d.DomainPD, d.OffDigitalInputs)
						}
						d.PDODI.Store(uint32(di))
					}
					// 0x6061 Op-mode display — the drive's ACTIVE operating mode.
					// Differs from 0x6060 (commanded mode) during mode transitions.
					// Only populated when the YAML maps op_mode_display (e.g. Delta).
					if d.PdoOpModeDisplayReady {
						omd := int8(feedback.mode)
						if !batchedIO {
							omd = int8(C.read_s8(d.DomainPD, d.OffOpModeDisplay))
						}
						d.PDOOpModeDisplay.Store(int32(omd))
					}

					output := pdoOutputWriter{pd: d.DomainPD, batched: batchedIO}
					buildPDOOutputs(d, status, &latchCounters[idx], &output)
					output.flush()

					// Queue this device's domain frame.
					C.ecrt_domain_queue(d.Domain)

				} // end per-device loop

				lastPDOTickNanos.Store(time.Now().UnixNano())
				processEnd := time.Now()

				// ── DC clock sync — required for ecrt_slave_config_dc() slaves ─
				// Sets the master's application time reference and distributes
				// SYNC0 timing to all DC-configured slaves. Must be called after
				// all ecrt_domain_queue() calls and before ecrt_master_send().
				// Safe to call unconditionally: IgH skips the DC datagrams
				// automatically when no slave has DC configured (Delta, M700).
				C.sync_dc_clocks(master)
				dcEnd := time.Now()

				// ── Send: one call flushes ALL queued domain frames ───────
				C.ecrt_master_send(master)
				timing.end(cycleStart, receiveEnd, processEnd, dcEnd, time.Now())
			}
		}
	}()

	return nil
}

// startPDOWatchdog launches one process-wide observer for the multi-device PDO loop.
// It does not attempt recovery; it logs stale/hung cyclic-task symptoms so operators
// can distinguish drive faults from master/cyclic stalls.
func startPDOWatchdog() {
	if !pdoWatchdogRunning.CompareAndSwap(false, true) {
		return
	}

	const (
		checkInterval  = 100 * time.Millisecond
		warnThreshold  = 50 * time.Millisecond
		errorThreshold = 500 * time.Millisecond
		reportCooldown = 5 * time.Second
	)

	go func() {
		logger.Info("[PDO-WATCHDOG] started — warn at >50ms, error at >500ms")
		var lastReportAt time.Time
		var lastReportLevel int
		for {
			time.Sleep(checkInterval)
			if !pdoActive.Load() {
				lastReportLevel = 0
				continue
			}
			age := PDOTickAge()
			now := time.Now()
			level := 0
			switch {
			case age >= errorThreshold:
				level = 2
			case age >= warnThreshold:
				level = 1
			}
			if level == 0 && lastReportLevel > 0 {
				logger.Info("[PDO-WATCHDOG] cyclic task recovered, tick age=", age)
				lastReportLevel = 0
				lastReportAt = time.Time{}
				continue
			}
			if level == 0 || (level == lastReportLevel && now.Sub(lastReportAt) < reportCooldown) {
				continue
			}
			if level == 2 {
				logger.Error("[PDO-WATCHDOG] cyclic task appears HUNG: tick age=", age, " — process restart likely required")
			} else {
				logger.Warn("[PDO-WATCHDOG] cyclic task running late: tick age=", age)
			}
			lastReportLevel = level
			lastReportAt = now
		}
	}()
}

// Phase 3B.1: optional native PDO cycle scheduler.
const (
	pdoCyclePeriod = time.Millisecond
	// Experimental anti-burst guard: skip phase slots that would schedule
	// successive cycle starts too close together. Does not change SYNC0.
	pdoNativeMinGap   = 750 * time.Microsecond
	pdoMaxClockBridge = 100 * time.Microsecond
)

type pdoCycleTimer struct {
	legacy      *time.Ticker
	anchor      time.Time
	anchorNS    int64
	deadline    time.Time
	lastStart   time.Time
	warn        func(string)
}

// Select once per cyclic-task start. The default deliberately remains the
// original Go ticker until the native mode is validated on the bench.
func newPDOCycleTimer(info, warn func(string)) *pdoCycleTimer {
	t := &pdoCycleTimer{warn: warn}
	switch os.Getenv("JAMUN_PDO_TIMER") {
	case "native":
		// Calibrate Go's monotonic Time against the Linux monotonic clock.
		// Choose the narrowest of five read brackets to reduce mapping error.
		var best time.Duration
		for i := 0; i < 5; i++ {
			before := time.Now()
			ns := int64(C.pdo3b_monotonic_ns())
			after := time.Now()
			if ns < 0 {
				t.useLegacy(fmt.Sprintf("native clock read failed: %v", syscall.Errno(-ns)))
				return t
			}
			span := after.Sub(before)
			if i == 0 || span < best {
				best = span
				t.anchor = before.Add(span / 2)
				t.anchorNS = ns
			}
		}
		if best > pdoMaxClockBridge {
			t.useLegacy(fmt.Sprintf("native clock calibration uncertain (bracket=%v)", best))
			return t
		}
		t.deadline = t.anchor
		info(fmt.Sprintf("[PDO-TIMER] mode=native period=1ms min_start_gap=750us clock_bracket=%v", best))
	case "", "legacy":
		info("[PDO-TIMER] mode=legacy period=1ms")
		t.legacy = time.NewTicker(pdoCyclePeriod)
	default:
		t.useLegacy("unrecognized JAMUN_PDO_TIMER value")
	}
	return t
}

func (t *pdoCycleTimer) useLegacy(reason string) {
	// A native timing failure is explicit in the log. Keep the previously
	// shipped cyclic scheduler available rather than silently stopping PDO.
	// No changes to motion admission, controlwords or reset paths.
	t.warn("[PDO-TIMER] fallback mode=legacy: " + reason)
	t.legacy = time.NewTicker(pdoCyclePeriod)
}

func (t *pdoCycleTimer) close() {
	if t.legacy != nil {
		t.legacy.Stop()
	}
}

// Advance on the original absolute 1 ms grid, skipping expired slots and
// slots that would violate the experimental minimum start-to-start gap.
// No burst of pending ticks is replayed, even after a multi-period stall.
func nextPDOCycleDeadline(previous, lastStart, now time.Time) time.Time {
	candidate := previous.Add(pdoCyclePeriod)
	limit := now.Add(time.Nanosecond) // the deadline must be in the future
	if !lastStart.IsZero() {
		earliest := lastStart.Add(pdoNativeMinGap)
		if earliest.After(limit) {
			limit = earliest
		}
	}
	if candidate.Before(limit) {
		delta := limit.Sub(candidate)
		slots := (delta-1)/pdoCyclePeriod + 1
		candidate = candidate.Add(slots * pdoCyclePeriod)
	}
	return candidate
}

func (t *pdoCycleTimer) wait(stop <-chan struct{}) (time.Time, bool) {
	if t.legacy == nil {
		// Stop has precedence before entering and after leaving native sleep.
		select {
		case <-stop:
			return time.Time{}, false
		default:
		}

		t.deadline = nextPDOCycleDeadline(t.deadline, t.lastStart, time.Now())
		deadlineNS := t.anchorNS + int64(t.deadline.Sub(t.anchor))
		rc := C.pdo3b_sleep_until_ns(C.int64_t(deadlineNS))
		if rc == 0 {
			select {
			case <-stop:
				return time.Time{}, false
			default:
				return t.deadline, true
			}
		}
		t.useLegacy(fmt.Sprintf("native absolute sleep failed: %v", syscall.Errno(rc)))
	}

	// Original Go ticker path, including selection of the stop signal.
	select {
	case <-stop:
		return time.Time{}, false
	case tick := <-t.legacy.C:
		return tick, true
	}
}
