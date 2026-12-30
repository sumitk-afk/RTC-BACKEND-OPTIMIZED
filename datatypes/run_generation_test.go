package datatypes

import "testing"

func TestExecutionGenerationCannotResumeAfterAbort(t *testing.T) {
	var ctl ExecutionController
	first := ctl.Begin()
	ctl.Abort()
	second := ctl.Begin()
	ctl.Finish(first)
	if ctl.IsCurrent(first) || !ctl.IsCurrent(second) {
		t.Fatal("retired run affected fresh run")
	}
	if ctl.CancellationReasonFor(first) != CancellationAbort {
		t.Fatal("abort reason lost")
	}
	ctl.Finish(second)
	if ctl.IsCurrent(second) {
		t.Fatal("finished run remains active")
	}
}
