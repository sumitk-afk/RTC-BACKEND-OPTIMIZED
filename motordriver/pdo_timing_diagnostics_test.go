package motordriver

import (
	"runtime/metrics"
	"strings"
	"testing"
	"time"
)

func TestPDOTimingCounts(t *testing.T) {
	r := newPDOTimingRecorder(2)
	base := time.Now()
	r.begin(base, base)
	r.domain(0, 2)
	r.exclusive(1)
	r.end(base, base.Add(10*time.Microsecond), base.Add(30*time.Microsecond), base.Add(40*time.Microsecond), base.Add(50*time.Microsecond))
	next := base.Add(3500*time.Microsecond)
	r.begin(next, base.Add(2*time.Millisecond))
	r.domain(0, 0)
	r.domain(1, 1)
	r.end(next, next.Add(100*time.Microsecond), next.Add(500*time.Microsecond), next.Add(600*time.Microsecond), next.Add(1100*time.Microsecond))
	w := r.active
	if w.cycles != 2 || w.late != 1 || w.overrun != 1 || w.skippedEstimate != 1 {
		t.Fatalf("incorrect counts: %+v", w)
	}
	if w.interval.count != 1 || w.interval.max != 3500*time.Microsecond || w.jitter.max != 2500*time.Microsecond {
		t.Fatalf("incorrect intervals: %+v", w)
	}
	if w.receive.min != 10*time.Microsecond || w.receive.max != 100*time.Microsecond || w.execution.max != 1100*time.Microsecond {
		t.Fatalf("incorrect execution statistics: %+v", w)
	}
	if w.axes[0].complete != 1 || w.axes[0].zero != 1 || w.axes[1].exclusive != 1 || w.axes[1].incomplete != 1 {
		t.Fatalf("incorrect per-axis statistics: %+v", w.axes)
	}
}

func TestPDOTimingSlowReporterDoesNotBlock(t *testing.T) {
	r := newPDOTimingRecorder(1)
	base := time.Now()
	r.active.reset(base)
	advance := func(at time.Time, state int) {
		r.begin(at, at)
		r.domain(0, state)
		r.end(at, at, at, at, at)
	}
	advance(base.Add(pdoTimingWindow), 2)
	// The first report is queued, but the reporter is not running.
	advance(base.Add(2*pdoTimingWindow), 0)
	advance(base.Add(3*pdoTimingWindow), 1)
	if r.dropped != 2 {
		t.Fatalf("dropped=%d; want 2", r.dropped)
	}
	old := <-r.ready
	if old.axes[0].complete != 1 || old.axes[0].zero != 0 || old.axes[0].incomplete != 0 {
		t.Fatal("queued report was modified while the reporter owned it")
	}
	r.free <- old
	advance(base.Add(4*pdoTimingWindow), 2)
	newReport := <-r.ready
	if newReport.droppedWindows != 2 || newReport.axes[0].complete != 1 || newReport.axes[0].incomplete != 0 {
		t.Fatalf("wrong resumed report: %+v", newReport)
	}
}

// Phase 3B.2.1: verify process-wide counters, including missed reporter
// windows. The sample elapsed time is deliberately not assumed to be 5s.
func TestPDORuntimeDelta(t *testing.T) {
	start := time.Now()
	before := pdoRuntimeSample{at: start, allocatedBytes: 1000, allocations: 10, gcCycles: 2, heapObjectsBytes: 100}
	after := pdoRuntimeSample{at: start.Add(10 * time.Second), allocatedBytes: 4000, allocations: 50, gcCycles: 3, heapObjectsBytes: 250}
	want := "[PDO-GC] scope=process interval=10.000s alloc_bytes=3000 alloc_objects=40 gc_cycles=1 gc_total=3 heap_objects_bytes=250"
	if got := formatPDORuntimeDelta(before, after); got != want {
		t.Fatalf("got %q; want %q", got, want)
	}
	if got := formatPDORuntimeDelta(after, before); !strings.Contains(got, "baseline reset") {
		t.Fatalf("expected invalid counter interval, got %q", got)
	}
	after.allocatedBytes = 999
	if got := formatPDORuntimeDelta(before, after); !strings.Contains(got, "baseline reset") {
		t.Fatalf("expected counter regression to reset baseline, got %q", got)
	}
}

func TestPDORuntimeSample(t *testing.T) {
	samples := []metrics.Sample{
		{Name: "/gc/heap/allocs:bytes"},
		{Name: "/gc/heap/allocs:objects"},
		{Name: "/gc/cycles/total:gc-cycles"},
		{Name: "/memory/classes/heap/objects:bytes"},
	}
	first, ok := readPDORuntimeSample(samples)
	if !ok || first.at.IsZero() {
		t.Fatal("expected runtime metrics to be available")
	}
	second, ok := readPDORuntimeSample(samples)
	if !ok || second.allocatedBytes < first.allocatedBytes ||
		second.allocations < first.allocations || second.gcCycles < first.gcCycles {
		t.Fatal("expected monotonic allocation and GC counters")
	}
	if _, ok := readPDORuntimeSample(nil); ok {
		t.Fatal("invalid sample list was accepted")
	}
	samples[0].Name = "/jamun/nonexistent:bytes"
	if _, ok := readPDORuntimeSample(samples); ok {
		t.Fatal("unsupported runtime metric was accepted")
	}
}

func TestPDORuntimeReporterOptIn(t *testing.T) {
	for _, mode := range []string{"", "1"} {
		t.Run("mode="+mode, func(t *testing.T) {
			t.Setenv("JAMUN_PDO_GC_DIAG", mode)
			r := newPDOTimingRecorder(1)
			base := time.Now()
			r.begin(base, base)
			r.domain(0, 2)
			r.end(base, base, base, base, base.Add(pdoTimingWindow))
			close(r.ready)
			var lines []string
			r.report([]string{"A"}, func(line string) {
				lines = append(lines, line)
			})
			var timing, wkc, gc int
			for _, line := range lines {
				switch {
				case strings.HasPrefix(line, "[PDO-TIMING]"):
					timing++
				case strings.HasPrefix(line, "[PDO-TIMING-WKC]"):
					wkc++
				case strings.HasPrefix(line, "[PDO-GC]"):
					gc++
				}
			}
			if timing != 1 || wkc != 1 {
				t.Fatalf("existing diagnostic lines changed: %v", lines)
			}
			if mode == "1" && gc != 2 || mode == "" && gc != 0 {
				t.Fatalf("unexpected GC output for mode %q: %v", mode, lines)
			}
		})
	}
}

func TestPhase4H2NativeLiveReportDue(t *testing.T) {
	for _, tc := range []struct {
		name                                         string
		elapsed                                      time.Duration
		detailed, ready, reportedReady, abnormal, want bool
	}{
		{"before minimum interval", 4999*time.Millisecond, true, true, true, true, false},
		{"startup", 5*time.Second, false, false, false, false, true},
		{"first ready interval", 5*time.Second, false, true, false, false, true},
		{"healthy INFO", 5*time.Second, false, true, true, false, false},
		{"healthy before boundary", 29999*time.Millisecond, false, true, true, false, false},
		{"healthy INFO boundary", 30*time.Second, false, true, true, false, true},
		{"abnormal counters", 5*time.Second, false, true, true, true, true},
		{"detailed", 5*time.Second, true, true, true, false, true},
	} {
		t.Run(tc.name, func(t *testing.T) {
			got := nativeLiveReportDue(tc.elapsed, tc.detailed, tc.ready, tc.reportedReady, tc.abnormal)
			if got != tc.want {
				t.Fatalf("report due=%t, want %t", got, tc.want)
			}
		})
	}
}
