package statusnotifier

import (
	"sync"
	channels "EtherCAT/channels"
	"EtherCAT/configparser"
	"EtherCAT/logger"
	"fmt"
	"math"
	"strconv"
	"time"
)

// UCAMNotifier UCAM specialized interface definition for status notifiers
type UCAMNotifier struct{}

// positionUIRefresh is a heartbeat for identical consecutive display readings.
// Changed readings still use the existing polling cadence (about 50 ms).
// This is UI telemetry only, not an encoder sample or motion-control timer.
const positionUIRefresh = 250 * time.Millisecond

// Position cache is per axis: an idle B update must not invalidate A's
// heartbeat cache. Advance it only after a successful nonblocking send.
type positionUISent struct {
	position string
	at       time.Time
	rawBits  uint64
	hasRaw   bool
}

type positionUIPublisher struct {
	mu          sync.Mutex
	lastChannel chan channels.SocketMessage
	last        map[string]positionUISent
}

var currentPositionPublisher positionUIPublisher

func (p *positionUIPublisher) tryQueue(ch chan channels.SocketMessage, message channels.SocketMessage, now time.Time) bool {
	p.mu.Lock()
	defer p.mu.Unlock()
	return p.tryQueueLocked(ch, message, now)
}

// tryQueueLocked is also used by the raw-value fast path below.
func (p *positionUIPublisher) tryQueueLocked(ch chan channels.SocketMessage, message channels.SocketMessage, now time.Time) bool {
	if p.lastChannel == ch {
		if last, ok := p.last[message.DriveName]; ok &&
			last.position == message.Position && now.Sub(last.at) < positionUIRefresh {
			return false
		}
	}

	select {
	case ch <- message:
		if p.lastChannel != ch || p.last == nil {
			p.lastChannel = ch
			p.last = make(map[string]positionUISent)
		}
		p.last[message.DriveName] = positionUISent{position: message.Position, at: now}
		return true
	default:
		return false
	}
}

// tryQueueValue avoids formatting an unchanged encoder display value every
// poll. Compare float bits (including signed zero), not an approximation;
// changed values still follow the existing three-decimal display contract.
func (p *positionUIPublisher) tryQueueValue(ch chan channels.SocketMessage, drive string, position float64, now time.Time) bool {
	p.mu.Lock()
	defer p.mu.Unlock()

	bits := math.Float64bits(position)
	var formatted string
	if last, ok := p.last[drive]; p.lastChannel == ch && ok && last.hasRaw && last.rawBits == bits {
		if now.Sub(last.at) < positionUIRefresh {
			return false
		}
		formatted = last.position
	} else {
		formatted = strconv.FormatFloat(position, 'f', 3, 64)
	}
	msg := channels.SocketMessage{Position: formatted, DriveName: drive, Event: "destination_position"}
	if !p.tryQueueLocked(ch, msg, now) {
		return false
	}
	last := p.last[drive]
	last.rawBits, last.hasRaw = bits, true
	p.last[drive] = last
	return true
}

// CurrentPosition notify the current position of the motor.
func (ucam UCAMNotifier) CurrentPosition(driveName string, position float64) {
	currentPositionPublisher.tryQueueValue(channels.BroadCastUIChannel, driveName, position, time.Now())
}

// DestinationPosition notify the destination position motor should rotate
func (ucam UCAMNotifier) DestinationPosition(driveName string, destPosition float32) {
	message := channels.SocketMessage{Data: fmt.Sprintf("%.3f", destPosition), DriveName: driveName, Event: "pos_data"}
	select {
	case channels.BroadCastUIChannel <- message:
	default:
	}
}

// Alarm raised
func (ucam UCAMNotifier) Alarm(alarm string) {
	channels.NoteAlarm(alarm) // record before the broadcast, which may be dropped
	message := channels.SocketMessage{Alarm: alarm, Event: "alarm_error"}
	select {
	case channels.BroadCastUIChannel <- message:
	default:
	}
}

// DriverError send driver error to the connected clients
func (ucam UCAMNotifier) DriverError(errorCode int) {
	// Keep the existing alarm path unchanged, but also publish the numeric
	// drive error using the event name consumed by the current UI Stats panel.
	// M700 reports 0xFF00|alarmID; other drives report the code directly.
	displayCode := errorCode
	if errorCode>>8 == 0xFF {
		displayCode = errorCode & 0xFF
	}
	message := channels.SocketMessage{Code: displayCode, Event: "drive_error_code"}
	select {
	case channels.BroadCastUIChannel <- message:
	default:
	}

	errID := errorCode - 65280
	if errID <= 0 {
		return
	}
	errString := configparser.GetErrorString(strconv.Itoa(errID))
	//errId 87 is when hardware emergency activated.
	if errID == 87 {
		logger.Warn("hardware emergency activated")
		channels.WriteCommandExecInput("stop_prog_exec", "")
	}
	// Call the package-level Alarm() (not ucam.Alarm() directly) so the
	// currentAlarmState cache in status_notifier.go is also updated.
	// If we called ucam.Alarm() here, new WebSocket clients connecting after
	// this error would get "No Alarms" from GetCurrentAlarm() instead of this
	// error string, because the cache update only happens in Alarm().
	Alarm(errString)
}

// DriverStatus notify whether the driver is connected or not.
func (ucam UCAMNotifier) DriverStatus(driveName, status string) {
	message := channels.SocketMessage{Data: status, Event: "driver_status"}
	select {
	case channels.BroadCastUIChannel <- message:
	default:
	}
}

func (ucam UCAMNotifier) NotifyIOStatus(ioStat IOStatus) {
	ioStatus := channels.IOStatus{ECS: ioStat.ECS, FIN: ioStat.FIN, SOLOP: ioStat.SOLOP, CL: ioStat.CL, DCL: ioStat.DCL, ALMIN: ioStat.ALMIN, ALMOUT: ioStat.ALMOUT, HOME: ioStat.HOME, POT: ioStat.POT, NOT: ioStat.NOT}
	msg := channels.SocketMessage{Event: "io_status", DriveName: ioStat.DriveName, IOStat: ioStatus}
	ioStatusPublisher.tryQueue(channels.BroadCastUIChannel, msg, time.Now())
}

func (ucam UCAMNotifier) SocketMessage(event string, msg string) {
	message := channels.SocketMessage{Data: msg, Event: event}
	select {
	case channels.BroadCastUIChannel <- message:
		return
	default:
	}
	if !hmiWaitsFor(event) {
		return // live data: dropping one update is harmless
	}
	// The HMI keeps buttons locked until it gets this reply: never drop it
	// just because the UI queue is momentarily full.
	select {
	case channels.BroadCastUIChannel <- message:
	case <-time.After(2 * time.Second):
		fmt.Println("[UI] queue full - could not send", event)
	}
}

// hmiWaitsFor lists the replies that unlock HMI buttons.
func hmiWaitsFor(event string) bool {
	switch event {
	case "reset_done", "emergency_done", "gotozero_done",
		"multiturn_reset_success", "multiturn_reset_failed":
		return true
	}
	return false
}

// io_status used to be sent every I/O cycle (about 100 per second per
// screen) even when nothing changed. A slow HMI browser falls behind; when
// 500 messages are queued for it the socket library drops the connection,
// and replies sent meanwhile (reset_done ...) are lost. Send only on a change,
// plus a refresh every ioStatusRefresh so the screen never shows stale data.
const ioStatusRefresh = 500 * time.Millisecond

type ioStatusSent struct {
	st channels.IOStatus
	at time.Time
}

type ioUIPublisher struct {
	mu          sync.Mutex
	lastChannel chan channels.SocketMessage
	last        map[string]ioStatusSent
}

var ioStatusPublisher ioUIPublisher

// Do not mark an I/O sample delivered until it is actually queued. In
// particular, if a changed clamp/FIN indication meets a full UI queue, the
// next poll can retry it immediately rather than waiting 500 ms. This changes
// only the UI notification; physical I/O and safety logic are untouched.
func (p *ioUIPublisher) tryQueue(ch chan channels.SocketMessage, msg channels.SocketMessage, now time.Time) bool {
	p.mu.Lock()
	defer p.mu.Unlock()
	if p.lastChannel == ch {
		if last, ok := p.last[msg.DriveName]; ok &&
			last.st == msg.IOStat && now.Sub(last.at) < ioStatusRefresh {
			return false
		}
	}
	select {
	case ch <- msg:
		if p.lastChannel != ch || p.last == nil {
			p.lastChannel = ch
			p.last = make(map[string]ioStatusSent)
		}
		p.last[msg.DriveName] = ioStatusSent{st: msg.IOStat, at: now}
		return true
	default:
		return false
	}
}
