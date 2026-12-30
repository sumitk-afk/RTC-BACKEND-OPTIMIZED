package main

import (
	"EtherCAT/channels"
	h "EtherCAT/commands"
	dt "EtherCAT/datatypes"
)

//CommandHandler type def
type CommandHandler struct {
}

//CreateHandler return an instance of rpm function
func CreateHandler() h.Handler {
	return CommandHandler{}
}

//Handle rpm command
func (r CommandHandler) Handle(cmd dt.Command, execContext *dt.ExecutionContext) []dt.ExecutionResult {
	results := []dt.ExecutionResult{}
	rpm := cmd.GetValue()
	_, err := dt.ParseProgramFeed(rpm)

	if err != nil {
		execContext.Err = err
		return results
	}

	if !execContext.TrialModeActive {

		result := dt.ExecutionResult{Description: "Set rpm to " + rpm}
		results = append(results, result)
		channels.OpenWaitChannel()
		driverAction := channels.DriverAction{Action: "SET_RPM", Value: rpm}
		//send the rpm value to driver action listener
		if !execContext.SubmitProgramAction(driverAction) {
			return results
		}
		//wait for the signal back from driver that rpm set successfully
		if !execContext.WaitForProgramAction() {
			return results
		}
	}
	return results
}

//CommandName name of the command
func (r CommandHandler) CommandName() string {
	return "rpm"
}

//Command used to lookup for plugins
var Command CommandHandler
