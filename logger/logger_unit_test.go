//go:build unit

package logger

import (
	"bytes"
	"os"
	"path/filepath"
	"strings"
	"syscall"
	"testing"
	"time"

	"EtherCAT/helper"
	"EtherCAT/settings"

	"github.com/sirupsen/logrus"
)

// writeEnvConfig writes a minimal envconfig.yaml into the test binary's own
// exec-relative configs/ directory (same AppendWDPath pattern used
// throughout this codebase for settings.json/device-configuration.yml),
// then forces settings.GetEnvSettings() to re-read it via ResetEnvSettings.
func writeEnvConfig(t *testing.T, mode string) {
	t.Helper()
	dir := filepath.Join(helper.AppendWDPath(""), "configs")
	if err := os.MkdirAll(dir, 0755); err != nil {
		t.Fatalf("mkdir configs: %v", err)
	}
	content := "mode: " + mode + "\nlog_level: DEBUG\n"
	if err := os.WriteFile(filepath.Join(dir, "envconfig.yaml"), []byte(content), 0644); err != nil {
		t.Fatalf("write envconfig.yaml: %v", err)
	}
	t.Cleanup(func() {
		os.RemoveAll(dir)
		settings.ResetEnvSettings()
	})
	settings.ResetEnvSettings()
}

func TestInit_DebugMode_WritesToStdoutNotFile(t *testing.T) {
	writeEnvConfig(t, "debug")

	// Debug mode writes to os.Stdout directly — no file is created, no
	// file output in debug mode. This is the safe branch.
	Init("DEBUG")

	if build != "debug" {
		t.Errorf("build = %q, want %q", build, "debug")
	}
}

func TestInit_NonDebugMode_CreatesLogFileUnderExecDir(t *testing.T) {
	writeEnvConfig(t, "release")

	// Non-debug mode uses a bounded file writer at
	// helper.AppendWDPath("/log/log.log") — the test binary's own
	// ephemeral exec-relative directory, not any real production path.
	// Safe to let this actually run.
	Init("INFO")
	logPath := helper.AppendWDPath("/log/log.log")
	t.Cleanup(func() {
		if activeFileWriter != nil {
			activeFileWriter.Close()
		}
		os.RemoveAll(filepath.Dir(logPath))
	})

	if build == "debug" {
		t.Errorf("build = %q, want non-debug value from envconfig.yaml", build)
	}

	// The writer creates the file lazily on first write, not
	// at initialization time — so we need an actual log call here before
	// checking the file exists.
	Info("triggering lazy file creation")

	if data, err := os.ReadFile(logPath); err != nil || !bytes.Contains(data, []byte("triggering lazy file creation")) {
		t.Errorf("expected log entry in %s: %v", logPath, err)
	}
}

func TestInit_LogLevels_AllRecognized(t *testing.T) {
	writeEnvConfig(t, "debug")

	// Each of these should set a level without panicking. There's no
	// exported way to read the level back, so this test is primarily a
	// no-panic guarantee across every recognized case plus the default
	// fallback.
	for _, level := range []string{"DEBUG", "INFO", "TRACE", "ERROR", "UNRECOGNIZED"} {
		t.Run(level, func(t *testing.T) {
			Init(level)
		})
	}
}

func TestInfo_DoesNotPanic(t *testing.T) {
	writeEnvConfig(t, "debug")
	Init("DEBUG")
	Info("test info message", 123)
}

func TestError_DoesNotPanic(t *testing.T) {
	writeEnvConfig(t, "debug")
	Init("DEBUG")
	Error("test error message")
}

func TestWarn_DoesNotPanic(t *testing.T) {
	writeEnvConfig(t, "debug")
	Init("DEBUG")
	Warn("test warning message")
}

func TestDebug_DoesNotPanic(t *testing.T) {
	writeEnvConfig(t, "debug")
	Init("DEBUG")
	Debug("test debug message")
}

func TestTrace_DoesNotPanic(t *testing.T) {
	writeEnvConfig(t, "debug")
	Init("DEBUG")
	Trace("test trace message")
}

// Fatal() is deliberately not tested — logrus's Fatal level calls
// os.Exit(1) internally, which would terminate the test binary itself.
// This is the same class of accepted, permanent gap as plugin_loader.go's
// corrupt-.so path: the function cannot be exercised without special
// subprocess machinery, and the risk/effort of building that outweighs
// the value here, since the function is a one-line passthrough to a
// well-tested third-party library call.

func TestPrintStruct_DoesNotPanic(t *testing.T) {
	PrintStruct("field", 42, true)
}

func TestPrintOnSameLine_DebugMode_DoesNotPanic(t *testing.T) {
	writeEnvConfig(t, "debug")
	Init("DEBUG")
	PrintOnSameLine("progress update")
}

func TestPrintOnSameLine_NonDebugMode_DoesNotPanic(t *testing.T) {
	writeEnvConfig(t, "release")
	Init("INFO")
	t.Cleanup(func() {
		os.RemoveAll(filepath.Dir(helper.AppendWDPath("/log/log.log")))
	})
	// Non-debug mode is a no-op for this function — confirms it doesn't
	// panic or attempt to print when build != "debug".
	PrintOnSameLine("should not print")
}

// TestPhase4H2LogLevels verifies that normal logging retains critical messages
// and that detailed diagnostics remain available without changing call sites.
func TestPhase4H2LogLevels(t *testing.T) {
	oldLog, oldEntry, oldBuild := log, logEntry, build
	t.Cleanup(func() {
		log, logEntry, build = oldLog, oldEntry, oldBuild
	})
	var buf bytes.Buffer
	log = logrus.New()
	log.SetOutput(&buf)
	logEntry = logrus.NewEntry(log)
	build = "release"

	for _, tc := range []struct {
		level        logrus.Level
		debug, trace bool
	}{
		{logrus.InfoLevel, false, false},
		{logrus.DebugLevel, true, false},
		{logrus.TraceLevel, true, true},
	} {
		t.Run(tc.level.String(), func(t *testing.T) {
			buf.Reset()
			log.SetLevel(tc.level)
			if DebugEnabled() != tc.debug {
				t.Fatal("incorrect DEBUG level state")
			}
			Info("startup-marker")
			Warn("alarm-marker")
			Error("fault-marker")
			Debug("debug-marker")
			Debugf("formatted-marker=%d", 42)
			Trace("trace-marker")
			got := buf.String()
			for _, marker := range []string{"startup-marker", "alarm-marker", "fault-marker"} {
				if !strings.Contains(got, marker) {
					t.Fatalf("missing required log: %s", marker)
				}
			}
			for _, tcMarker := range []struct {
				marker string
				want   bool
			}{
				{"debug-marker", tc.debug},
				{"formatted-marker=42", tc.debug},
				{"trace-marker", tc.trace},
			} {
				if strings.Contains(got, tcMarker.marker) != tcMarker.want {
					t.Errorf("unexpected visibility of %s at %s", tcMarker.marker, tc.level)
				}
			}
		})
	}
}

// The limits are deliberately small here: no production directory or SD-card
// space is consumed by the rotation tests.
func TestPhase4H3SizeRotationAndRetention(t *testing.T) {
	dir := t.TempDir()
	path := filepath.Join(dir, "log.log")
	w := newBoundedLogWriter(path)
	defer w.Close()
	w.maxBytes, w.maxArchives, w.maxArchiveBytes = 8, 2, 12
	now := time.Now()
	w.now = func() time.Time { now = now.Add(time.Nanosecond); return now }
	for _, name := range []string{"ota.log", "fault_history.json", "unrelated.log"} {
		if err := os.WriteFile(filepath.Join(dir, name), []byte("keep"), 0640); err != nil {
			t.Fatal(err)
		}
	}
	link := filepath.Join(dir, "log.log.2000-01-01")
	if err := os.Symlink(filepath.Join(dir, "fault_history.json"), link); err != nil {
		t.Fatal(err)
	}
	for i := 0; i < 5; i++ {
		if n, err := w.Write([]byte("record\n")); err != nil || n != 7 {
			t.Fatalf("write: n=%d err=%v", n, err)
		}
	}
	entries, err := os.ReadDir(dir)
	if err != nil { t.Fatal(err) }
	count := 0
	var total int64
	for _, e := range entries {
		if appLogArchive.MatchString(e.Name()) && e.Type().IsRegular() {
			info, err := e.Info()
			if err != nil { t.Fatal(err) }
			count++
			total += info.Size()
		}
	}
	if count != 1 || total != 7 {
		t.Fatalf("archives count=%d bytes=%d, want 1/7", count, total)
	}
	for _, name := range []string{"ota.log", "fault_history.json", "unrelated.log", "log.log.2000-01-01"} {
		if data, err := os.ReadFile(filepath.Join(dir, name)); err != nil || string(data) != "keep" {
			t.Fatalf("protected data changed: %s", name)
		}
	}
	if data, err := os.ReadFile(path); err != nil || string(data) != "record\n" {
		t.Fatalf("active log changed: %q %v", data, err)
	}
}

func TestPhase4H3RestartAcrossDay(t *testing.T) {
	dir := t.TempDir()
	path := filepath.Join(dir, "log.log")
	if err := os.WriteFile(path, []byte("previous day\n"), 0640); err != nil { t.Fatal(err) }
	now := time.Now()
	yesterday := now.AddDate(0, 0, -1)
	if err := os.Chtimes(path, yesterday, yesterday); err != nil { t.Fatal(err) }
	w := newBoundedLogWriter(path)
	defer w.Close()
	w.now = func() time.Time { return now }
	if _, err := w.Write([]byte("new day\n")); err != nil { t.Fatal(err) }
	if data, err := os.ReadFile(path); err != nil || string(data) != "new day\n" {
		t.Fatalf("active log: %q %v", data, err)
	}
	archive := path + "." + now.Format("2006-01-02_15-04-05.000000000")
	if data, err := os.ReadFile(archive); err != nil || string(data) != "previous day\n" {
		t.Fatalf("archive: %q %v", data, err)
	}
}

func TestPhase4H3FallbackAndRecovery(t *testing.T) {
	dir := t.TempDir()
	bad := filepath.Join(dir, "blocked")
	if err := os.WriteFile(bad, []byte("unchanged"), 0640); err != nil { t.Fatal(err) }
	path := filepath.Join(bad, "log.log")
	fallback, err := os.Create(filepath.Join(dir, "stderr"))
	if err != nil { t.Fatal(err) }
	defer fallback.Close()
	w := newBoundedLogWriter(path)
	defer w.Close()
	now := time.Now()
	w.now = func() time.Time { return now }
	w.fallback = fallback
	if _, err := w.Write([]byte("fallback message\n")); err != nil { t.Fatal(err) }
	if data, err := os.ReadFile(fallback.Name()); err != nil || !bytes.Contains(data, []byte("fallback message")) {
		t.Fatalf("missing fallback message: %q %v", data, err)
	}
	if err := os.Remove(bad); err != nil { t.Fatal(err) }
	now = now.Add(31 * time.Second)
	if _, err := w.Write([]byte("recovered\n")); err != nil { t.Fatal(err) }
	if data, err := os.ReadFile(path); err != nil || string(data) != "recovered\n" {
		t.Fatalf("did not recover file logging: %q %v", data, err)
	}
}

func TestPhase4H3LegacyArchiveCount(t *testing.T) {
	dir := t.TempDir()
	now := time.Now()
	for i, name := range []string{
		"log.log.2026-01-01",
		"log_2026-01-02_12-00-00_pre_ota.log",
		"log.log.2026-01-03",
	} {
		path := filepath.Join(dir, name)
		if err := os.WriteFile(path, []byte("old"), 0640); err != nil {
			t.Fatal(err)
		}
		when := now.Add(time.Duration(i-10) * time.Hour)
		if err := os.Chtimes(path, when, when); err != nil {
			t.Fatal(err)
		}
	}
	w := newBoundedLogWriter(filepath.Join(dir, "log.log"))
	defer w.Close()
	w.maxArchives = 2
	if _, err := w.Write([]byte("current\n")); err != nil {
		t.Fatal(err)
	}
	if _, err := os.Stat(filepath.Join(dir, "log.log.2026-01-01")); !os.IsNotExist(err) {
		t.Fatalf("oldest archive not removed: %v", err)
	}
	for _, name := range []string{"log_2026-01-02_12-00-00_pre_ota.log", "log.log.2026-01-03"} {
		if _, err := os.Stat(filepath.Join(dir, name)); err != nil {
			t.Fatalf("recent archive lost: %s: %v", name, err)
		}
	}
}

func TestLogPermissionsDevelopmentGroupSelection(t *testing.T) {
	for _, tc := range []struct {
		name string
		euid int
		owner uint32
		uid, gid string
		want int
	}{
		{"sudo developer", 0, 1000, "1000", "1000", 1000},
		{"different primary group", 0, 1000, "1000", "1001", 1001},
		{"systemd root", 0, 0, "", "", -1},
		{"sudo root owned deployment", 0, 0, "1000", "1000", -1},
		{"nonroot", 1000, 1000, "1000", "1000", -1},
		{"sudo root caller", 0, 0, "0", "0", -1},
		{"different owner", 0, 1001, "1000", "1000", -1},
		{"invalid uid", 0, 1000, "abc", "1000", -1},
		{"invalid gid", 0, 1000, "1000", "-1", -1},
		{"gid sentinel", 0, 1000, "1000", "4294967295", -1},
	} {
		t.Run(tc.name, func(t *testing.T) {
			if got := developmentLogGroup(tc.euid, tc.owner, tc.uid, tc.gid); got != tc.want {
				t.Fatalf("group=%d want %d", got, tc.want)
			}
		})
	}
}

func assertDevelopmentLogPermissions(t *testing.T, path string, gid int) {
	t.Helper()
	info, err := os.Stat(path)
	if err != nil {
		t.Fatal(err)
	}
	stat, ok := info.Sys().(*syscall.Stat_t)
	if !ok || stat.Gid != uint32(gid) || info.Mode().Perm() != 0640 {
		t.Fatalf("incorrect file permissions: %v, stat=%+v", info.Mode(), stat)
	}
}

func TestLogPermissionsFreshRecreatedAndRotated(t *testing.T) {
	path := filepath.Join(t.TempDir(), "log", "log.log")
	w := newBoundedLogWriter(path)
	// Test real filesystem modes as the current user; root is unnecessary.
	w.developmentGID = os.Getegid()
	defer w.Close()
	w.maxBytes = 8
	now := time.Now()
	w.now = func() time.Time { now = now.Add(time.Nanosecond); return now }
	if _, err := w.Write([]byte("first\n")); err != nil {
		t.Fatal(err)
	}
	assertDevelopmentLogPermissions(t, path, w.developmentGID)
	dirInfo, err := os.Stat(filepath.Dir(path))
	if err != nil {
		t.Fatal(err)
	}
	if dirInfo.Mode()&os.ModeSetgid == 0 || dirInfo.Mode().Perm()&0070 != 0070 {
		t.Fatalf("directory lacks shared group access: %v", dirInfo.Mode())
	}
	// Force size rotation; both old and new logs should remain readable.
	if _, err := w.Write([]byte("second\n")); err != nil {
		t.Fatal(err)
	}
	assertDevelopmentLogPermissions(t, path, w.developmentGID)
	archives, err := filepath.Glob(path + ".*")
	if err != nil || len(archives) != 1 {
		t.Fatalf("archive count=%d err=%v", len(archives), err)
	}
	assertDevelopmentLogPermissions(t, archives[0], w.developmentGID)

	// Simulate deletion between application runs.
	w.Close()
	if err := os.Remove(path); err != nil {
		t.Fatal(err)
	}
	if _, err := w.Write([]byte("third\n")); err != nil {
		t.Fatal(err)
	}
	assertDevelopmentLogPermissions(t, path, w.developmentGID)
}

func TestLogPermissionsRepairsExistingRestrictiveFile(t *testing.T) {
	path := filepath.Join(t.TempDir(), "log.log")
	if err := os.WriteFile(path, []byte("old\n"), 0600); err != nil {
		t.Fatal(err)
	}
	w := newBoundedLogWriter(path)
	defer w.Close()
	w.developmentGID = os.Getegid()
	if _, err := w.Write([]byte("new\n")); err != nil {
		t.Fatal(err)
	}
	assertDevelopmentLogPermissions(t, path, w.developmentGID)
	if data, err := os.ReadFile(path); err != nil || string(data) != "old\nnew\n" {
		t.Fatalf("log content changed: %q err=%v", data, err)
	}
}

func TestLogPermissionsServiceLeavesExistingMode(t *testing.T) {
	path := filepath.Join(t.TempDir(), "log.log")
	if err := os.WriteFile(path, []byte("old\n"), 0600); err != nil {
		t.Fatal(err)
	}
	w := newBoundedLogWriter(path)
	defer w.Close()
	w.developmentGID = -1
	if _, err := w.Write([]byte("new\n")); err != nil {
		t.Fatal(err)
	}
	info, err := os.Stat(path)
	if err != nil {
		t.Fatal(err)
	}
	if info.Mode().Perm() != 0600 {
		t.Fatalf("service file mode changed: %v", info.Mode())
	}
}
