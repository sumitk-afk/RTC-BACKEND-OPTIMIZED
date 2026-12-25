package channels

import (
	"fmt"
	"time"
)

// cmdExecInputSendTimeout bounds how long a caller waits for the command
// executor to accept a message. Reset, the alarm poller and the socket
// handlers all call WriteCommandExecInput; a blocking send here froze the
// whole Reset (no reset_done -> HMI locked) whenever the executor was busy.
const cmdExecInputSendTimeout = 2 * time.Second
/*
This channel will be used to send input commands to command executors when in the middle of executing a program

For e.g. user can change the execution to single or continuous. Send emergency stop or stop execution of the program etc.
*/

// CommandExecInput holds the input data for the command executor
type CommandExecInput struct {
	InputType string
	Data      string
}

// CommandExecInputChannel channel used by command executor to alter the command execution pattern
var CommandExecInputChannel chan CommandExecInput

//WriteCommandExecInput writes the data to the CommandExecInputChannel
func WriteCommandExecInput(inputType string, data string) {
	cmdExecInput := CommandExecInput{InputType: inputType, Data: data}
	if CommandExecInputChannel == nil {
		fmt.Println("⚠️ CommandExecInputChannel is nil. Cannot send:", cmdExecInput)
		return
	}
	select {
	case CommandExecInputChannel <- cmdExecInput:
	default:
		// Queue full: wait a bounded time instead of forever.
		select {
		case CommandExecInputChannel <- cmdExecInput:
		case <-time.After(cmdExecInputSendTimeout):
			fmt.Println("[CMD-EXEC-INPUT] executor busy - dropped:", cmdExecInput.InputType)
		}
	}
}
