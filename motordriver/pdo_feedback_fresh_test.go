package motordriver

import (
	"testing"
	"time"
)

func TestFreshCompletePDORejectsUninitializedAndStale(t *testing.T) {
	d := &MasterDevice{}
	if freshCompletePDO(d) {
		t.Fatal("uninitialized feedback accepted")
	}
	d.notePDOWorkingCounter(wcComplete)
	if !freshCompletePDO(d) {
		t.Fatal("fresh complete exchange rejected")
	}
	d.pdoLastCompleteNanos.Store(time.Now().Add(-time.Second).UnixNano())
	if freshCompletePDO(d) {
		t.Fatal("stale feedback accepted")
	}
	d.notePDOWorkingCounter(wcIncomplete)
	if freshCompletePDO(d) {
		t.Fatal("incomplete exchange accepted")
	}
}
