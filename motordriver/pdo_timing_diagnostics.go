package motordriver

import (
	"fmt"
	"os"
	"runtime/metrics"
	"time"
)

// Phase 3A: observational only. The cyclic goroutine owns its current
// window. The reporter owns completed windows until it returns them.
const pdoTimingPeriod = time.Millisecond
const pdoTimingWindow = 5 * time.Second

type pdoDurationStats struct {
	count uint64
	min, max, sum time.Duration
}

func (s *pdoDurationStats) add(d time.Duration) {
	if s.count == 0 || d < s.min {
		s.min = d
	}
	if d > s.max {
		s.max = d
	}
	s.count++
	s.sum += d
}

func (s pdoDurationStats) summary() string {
	if s.count == 0 {
		return "n/a"
	}
	return fmt.Sprintf("%.1f/%.1f/%.1f", float64(s.min)/1000, float64(s.sum)/float64(s.count)/1000, float64(s.max)/1000)
}

type pdoDomainTiming struct {
	complete, incomplete, zero, unknown, exclusive uint64
}

type pdoTimingReport struct {
	start time.Time
	elapsed time.Duration
	cycles, late, overrun, skippedEstimate uint64
	droppedWindows uint64
	interval, jitter, wakeDelay, receive, process, dc, send, execution pdoDurationStats
	axes []pdoDomainTiming
}

func (r *pdoTimingReport) reset(at time.Time) {
	axes := r.axes
	clear(axes)
	*r = pdoTimingReport{start: at, axes: axes}
}

type pdoTimingRecorder struct {
	active *pdoTimingReport
	free chan *pdoTimingReport
	ready chan *pdoTimingReport
	lastStart, lastTick time.Time
	dropped uint64
}

func newPDOTimingRecorder(axisCount int) *pdoTimingRecorder {
	r := &pdoTimingRecorder{
		active: &pdoTimingReport{axes: make([]pdoDomainTiming, axisCount)},
		free: make(chan *pdoTimingReport, 1),
		ready: make(chan *pdoTimingReport, 1),
	}
	r.free <- &pdoTimingReport{axes: make([]pdoDomainTiming, axisCount)}
	return r
}

func (r *pdoTimingRecorder) begin(start, tick time.Time) {
	w := r.active
	if w.start.IsZero() {
		w.start = start
	}
	w.cycles++
	delay := start.Sub(tick)
	if delay < 0 {
		delay = 0
	}
	w.wakeDelay.add(delay)
	if delay >= pdoTimingPeriod {
		w.late++
	}
	if !r.lastStart.IsZero() {
		gap := start.Sub(r.lastStart)
		w.interval.add(gap)
		jitter := gap - pdoTimingPeriod
		if jitter < 0 {
			jitter = -jitter
		}
		w.jitter.add(jitter)
		// Ticker timestamps may be adjusted by Go. This is an estimate of
		// skipped nominal slots, not a hardware or exact lost-frame count.
		slots := (tick.Sub(r.lastTick) + pdoTimingPeriod/2) / pdoTimingPeriod
		if slots > 1 {
			w.skippedEstimate += uint64(slots - 1)
		}
	}
	r.lastStart, r.lastTick = start, tick
}

func (r *pdoTimingRecorder) domain(idx, state int) {
	a := &r.active.axes[idx]
	switch state {
	case 0:
		a.zero++
	case 1:
		a.incomplete++
	case 2:
		a.complete++
	default:
		a.unknown++
	}
}

func (r *pdoTimingRecorder) exclusive(idx int) {
	r.active.axes[idx].exclusive++
}

func (r *pdoTimingRecorder) end(start, received, processed, synced, sent time.Time) {
	w := r.active
	w.receive.add(received.Sub(start))
	w.process.add(processed.Sub(received))
	w.dc.add(synced.Sub(processed))
	w.send.add(sent.Sub(synced))
	execution := sent.Sub(start)
	w.execution.add(execution)
	if execution > pdoTimingPeriod {
		w.overrun++
	}
	// Rate uses a wall-duration window measured with Go's monotonic clock.
	// A blocked reporter must never delay the PDO task.
	if sent.Sub(w.start) < pdoTimingWindow {
		return
	}
	w.elapsed = sent.Sub(w.start)
	w.droppedWindows = r.dropped
	select {
	case spare := <-r.free:
		// The spare is returned only after the previous ready report was
		// consumed, so this channel necessarily has space.
		r.ready <- w
		r.active = spare
		r.active.reset(sent)
		r.dropped = 0
	default:
		r.dropped++
		w.reset(sent)
	}
}

func (r *pdoTimingRecorder) report(axisNames []string, log func(string)) {
	// Optional process-wide heap/GC telemetry, collected only by this
	// non-cyclic reporter. No ReadMemStats, forced GC or runtime tuning.
	var runtimeSamples []metrics.Sample
	var previousRuntime pdoRuntimeSample
	if os.Getenv("JAMUN_PDO_GC_DIAG") == "1" {
		runtimeSamples = []metrics.Sample{
			{Name: "/gc/heap/allocs:bytes"},
			{Name: "/gc/heap/allocs:objects"},
			{Name: "/gc/cycles/total:gc-cycles"},
			{Name: "/memory/classes/heap/objects:bytes"},
		}
		var ok bool
		previousRuntime, ok = readPDORuntimeSample(runtimeSamples)
		if !ok {
			log("[PDO-GC] unavailable: expected runtime metrics not supported")
			runtimeSamples = nil
		} else {
			log("[PDO-GC] enabled: process-wide allocation and collection counters")
		}
	}
	for w := range r.ready {
		rate := float64(w.cycles) / w.elapsed.Seconds()
		log(fmt.Sprintf("[PDO-TIMING] window=%.3fs cycles=%d rate=%.1fHz interval_us(min/avg/max)=%s jitter_abs_us=%s wake_delay_us=%s receive_us=%s process_us=%s dc_us=%s send_us=%s execution_us=%s late_ge_1ms=%d execution_over_1ms=%d estimated_skipped_ticks=%d dropped_windows=%d",
			w.elapsed.Seconds(), w.cycles, rate, w.interval.summary(), w.jitter.summary(), w.wakeDelay.summary(),
			w.receive.summary(), w.process.summary(), w.dc.summary(), w.send.summary(), w.execution.summary(),
			w.late, w.overrun, w.skippedEstimate, w.droppedWindows))
		for i, a := range w.axes {
			log(fmt.Sprintf("[PDO-TIMING-WKC] axis=%s complete=%d incomplete=%d zero=%d unknown=%d sdo_exclusive_skipped=%d",
				axisNames[i], a.complete, a.incomplete, a.zero, a.unknown, a.exclusive))
		}
		r.free <- w
		// Return the completed timing buffer before sampling/logging GC
		// counters, so the producer can immediately reuse it.
		if runtimeSamples != nil {
			current, ok := readPDORuntimeSample(runtimeSamples)
			if !ok {
				log("[PDO-GC] unavailable: expected runtime metrics not supported")
				runtimeSamples = nil
			} else {
				log(formatPDORuntimeDelta(previousRuntime, current))
				previousRuntime = current
			}
		}
	}
}

// These are process-wide counters, not PDO-only allocations. A sample interval
// is the actual reporter-to-reporter time, not the nominal PDO window length.
type pdoRuntimeSample struct {
	at                          time.Time
	allocatedBytes, allocations uint64
	gcCycles, heapObjectsBytes  uint64
}

func readPDORuntimeSample(samples []metrics.Sample) (pdoRuntimeSample, bool) {
	if len(samples) != 4 {
		return pdoRuntimeSample{}, false
	}
	metrics.Read(samples)
	for _, sample := range samples {
		if sample.Value.Kind() != metrics.KindUint64 {
			return pdoRuntimeSample{}, false
		}
	}
	return pdoRuntimeSample{
		at:               time.Now(),
		allocatedBytes:   samples[0].Value.Uint64(),
		allocations:      samples[1].Value.Uint64(),
		gcCycles:         samples[2].Value.Uint64(),
		heapObjectsBytes: samples[3].Value.Uint64(),
	}, true
}

func formatPDORuntimeDelta(previous, current pdoRuntimeSample) string {
	elapsed := current.at.Sub(previous.at)
	if elapsed <= 0 || current.allocatedBytes < previous.allocatedBytes ||
		current.allocations < previous.allocations || current.gcCycles < previous.gcCycles {
		return "[PDO-GC] invalid counter interval; baseline reset"
	}
	return fmt.Sprintf("[PDO-GC] scope=process interval=%.3fs alloc_bytes=%d alloc_objects=%d gc_cycles=%d gc_total=%d heap_objects_bytes=%d",
		elapsed.Seconds(), current.allocatedBytes-previous.allocatedBytes,
		current.allocations-previous.allocations, current.gcCycles-previous.gcCycles,
		current.gcCycles, current.heapObjectsBytes)
}
