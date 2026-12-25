package channels

import (
	"sync"
	"time"
)

// cmdCompleteMu makes the "is a command waiting?" check and the completion
// send one step. Before, two goroutines (the stop handler and the motor
// driver) could both see isChannelOpen=true and both send; the extra
// completion stayed in the 1-slot buffer. The next sender then blocked
// forever, and with it whatever goroutine sent it (command executor input
// listener -> Reset could never finish -> HMI frozen).
var cmdCompleteMu sync.Mutex

//CommandExecStatus communicate to the command handler about the
//completion of execution via this struct. The command handler will wait for this
//message via channel
type CommandExecStatus struct {
	Completed bool
}

//CommandExecStatusChannel required command handlers listen to this channel
//and quit the command when it receives Completed signal from motor driver.
var CommandExecStatusChannel chan CommandExecStatus

var SingleModeChannel chan CommandExecStatus

var isChannelOpen bool
var isSingleModeOpen bool

func init() {
	CommandExecStatusChannel = make(chan CommandExecStatus, 1)
	// Buffered (1): Stop/Reset can release a waiting single-block program
	// even if it reaches the wait a moment later.
	SingleModeChannel = make(chan CommandExecStatus, 1)
}

//OpenWaitChannel open the channel that commands are waiting. If the channel is open in WaitTillCmdComplete
//there is a chance that caller might send data back before the channel is open and cause errors.
func OpenWaitChannel() {
	// if CommandExecStatusChannel != nil {
	// 	close(CommandExecStatusChannel)
	// 	CommandExecStatusChannel = nil
	// }

	cmdCompleteMu.Lock()
	defer cmdCompleteMu.Unlock()
	// Drop a stale completion left over from an aborted command, so the new
	// command does not "complete" before it has even started.
	select {
	case <-CommandExecStatusChannel:
	default:
	}
	isChannelOpen = true
}

//OpenSingleModeChannel set as single block command exec mode
func OpenSingleModeChannel() {
	cmdCompleteMu.Lock()
	defer cmdCompleteMu.Unlock()
	select { // drop a stale "next line" / release
	case <-SingleModeChannel:
	default:
	}
	isSingleModeOpen = true
}

//WaitTillCmdComplete command hanlders can call this function and will keep them
//wait until the motor driver completes the desired action.
func WaitTillCmdComplete() {
	cmdCompleteMu.Lock()
	open := isChannelOpen
	cmdCompleteMu.Unlock()
	if !open {
		return
	}
	// for {
	// 	msg := <-CommandExecStatusChannel
	// 	if msg.Completed == true {
	// 		break
	// 	}
	// }
	<-CommandExecStatusChannel
	cmdCompleteMu.Lock()
	isChannelOpen = false
	cmdCompleteMu.Unlock()
}

// WaitProgramCompletion waits for the legacy completion signal but also
// retires the wait if its own program generation is cancelled. No fixed
// motion timeout is introduced: ECS can legitimately wait indefinitely.
func WaitProgramCompletion(cancelled func() bool) bool {
	ticker := time.NewTicker(20 * time.Millisecond)
	defer ticker.Stop()
	for {
		if cancelled() {
			cmdCompleteMu.Lock()
			isChannelOpen = false
			cmdCompleteMu.Unlock()
			return false
		}
		cmdCompleteMu.Lock()
		open := isChannelOpen
		cmdCompleteMu.Unlock()
		select {
		case msg := <-CommandExecStatusChannel:
			cmdCompleteMu.Lock()
			isChannelOpen = false
			cmdCompleteMu.Unlock()
			return msg.Completed && !cancelled()
		default:
			if !open {
				return !cancelled()
			}
		}
		select {
		case msg := <-CommandExecStatusChannel:
			cmdCompleteMu.Lock()
			isChannelOpen = false
			cmdCompleteMu.Unlock()
			return msg.Completed && !cancelled()
		case <-ticker.C:
		}
	}
}

//WaitTillSingleModeComplete wait for the command from ui to proceed to next command
// It returns false when the wait was ended by Stop/Reset/Emergency
// (ReleaseSingleModeWait) instead of the operator's "next line".
func WaitTillSingleModeComplete() bool {
	cmdCompleteMu.Lock()
	open := isSingleModeOpen
	cmdCompleteMu.Unlock()
	if !open {
		return true
	}
	msg := <-SingleModeChannel
	cmdCompleteMu.Lock()
	isSingleModeOpen = false
	cmdCompleteMu.Unlock()
	return msg.Completed
}

//NotifyCmdComplete motor drivers can call this function to notify command handlers
//that the execution of the command is now complete
func NotifyCmdComplete() {
	cmdCompleteMu.Lock()
	defer cmdCompleteMu.Unlock()
	if isChannelOpen {
		msg := CommandExecStatus{Completed: true}
		// Never block: if a completion is already waiting in the buffer, the
		// command is already released and a second one adds nothing.
		select {
		case CommandExecStatusChannel <- msg:
		default:
		}
	}
	isChannelOpen = false
}

//NotifySingleModeComplete ui notified to move to next command
func NotifySingleModeComplete() {
	cmdCompleteMu.Lock()
	defer cmdCompleteMu.Unlock()
	if isSingleModeOpen {
		select {
		case SingleModeChannel <- CommandExecStatus{Completed: true}:
		default: // already released
		}
	}
}

// ReleaseSingleModeWait frees a program waiting in single-block mode for
// "next line". Called on Stop, Reset and Emergency: before, a program
// stopped during that wait stayed blocked forever, kept the run lock, and
// every later program start was rejected as "already running" until the
// application was restarted.
func ReleaseSingleModeWait() {
	cmdCompleteMu.Lock()
	defer cmdCompleteMu.Unlock()
	if !isSingleModeOpen {
		return
	}
	select {
	case SingleModeChannel <- CommandExecStatus{Completed: false}:
	default:
	}
}
