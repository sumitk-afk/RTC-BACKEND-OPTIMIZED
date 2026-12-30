package logger

import (
	"fmt"
	"os"
	"path/filepath"
	"regexp"
	"runtime"
	"sort"
	"strconv"
	"strings"
	"sync"
	"syscall"
	"time"

	"EtherCAT/helper"
	settings "EtherCAT/settings"

	"github.com/sirupsen/logrus"
)

var log = logrus.New()
var build = "debug"
var logEntry = logrus.NewEntry(log)
var activeFileWriter *boundedLogWriter

const (
	maxLogFileBytes    int64 = 8 * 1024 * 1024
	maxLogArchives          = 8
	maxLogArchiveBytes int64 = 64 * 1024 * 1024
)

// Match only application log archives created by the old logger, OTA scripts,
// or this writer. Never match the active log, OTA journal, or fault history.
var appLogArchive = regexp.MustCompile(`^(log\.log\.[0-9]{4}-[0-9]{2}-[0-9]{2}(_[0-9]{2}-[0-9]{2}-[0-9]{2}\.[0-9]{9})?|log_[0-9]{4}-[0-9]{2}-[0-9]{2}_[0-9]{2}-[0-9]{2}-[0-9]{2}_(pre_ota|pre_rollback|interrupted_ota|ota_failed)\.log)$`)

type boundedLogWriter struct {
	mu              sync.Mutex
	path            string
	file            *os.File
	size            int64
	day             string
	maxBytes        int64
	maxArchives     int
	maxArchiveBytes int64
	now             func() time.Time
	retryAt         time.Time
	fallback        *os.File
	developmentGID  int // -1: keep normal service ownership
}

func newBoundedLogWriter(path string) *boundedLogWriter {
	return &boundedLogWriter{
		path: path, maxBytes: maxLogFileBytes, maxArchives: maxLogArchives,
		maxArchiveBytes: maxLogArchiveBytes, now: time.Now, fallback: os.Stderr,
		developmentGID: sudoDevelopmentLogGroup(path),
	}
}

// Select the invoking user's group only for a sudo launch from a project
// owned by that user. A normal root-owned systemd/OTA installation retains
// its existing ownership policy. No hard-coded user name or GID.
func developmentLogGroup(euid int, ownerUID uint32, sudoUID, sudoGID string) int {
	if euid != 0 {
		return -1
	}
	uid, uidErr := strconv.ParseUint(sudoUID, 10, 32)
	gid, gidErr := strconv.ParseUint(sudoGID, 10, 32)
	if uidErr != nil || gidErr != nil || uid == 0 || uid != uint64(ownerUID) ||
		gid == uint64(^uint32(0)) || uint64(int(gid)) != gid || int(gid) < 0 {
		return -1
	}
	return int(gid)
}

func sudoDevelopmentLogGroup(path string) int {
	if os.Geteuid() != 0 {
		return -1
	}
	info, err := os.Stat(filepath.Dir(filepath.Dir(path)))
	if err != nil {
		return -1
	}
	stat, ok := info.Sys().(*syscall.Stat_t)
	if !ok {
		return -1
	}
	return developmentLogGroup(os.Geteuid(), stat.Uid, os.Getenv("SUDO_UID"), os.Getenv("SUDO_GID"))
}

// Give the development group access to the log directory and preserve the
// setgid bit so all future files inherit the same group. Keep existing owner
// and other-access bits; only the log directory is adjusted, never the tree.
func (w *boundedLogWriter) prepareDevelopmentLogDir(dir string) error {
	f, err := os.OpenFile(dir, os.O_RDONLY|syscall.O_DIRECTORY|syscall.O_NOFOLLOW, 0)
	if err != nil {
		return err
	}
	defer f.Close()
	info, err := f.Stat()
	if err != nil {
		return err
	}
	stat, ok := info.Sys().(*syscall.Stat_t)
	if !ok || !info.IsDir() {
		return fmt.Errorf("cannot inspect log directory ownership: %s", dir)
	}
	// Chown may clear setgid. Restore it after any group change.
	groupChanged := uint32(w.developmentGID) != stat.Gid
	if groupChanged {
		if err := f.Chown(-1, w.developmentGID); err != nil {
			return err
		}
	}
	original := info.Mode() & (os.ModePerm | os.ModeSetuid | os.ModeSetgid | os.ModeSticky)
	wanted := original | os.ModeSetgid | 0070
	if groupChanged || original != wanted {
		return f.Chmod(wanted)
	}
	return nil
}

// A restrictive umask or a log left over from an earlier build must not
// prevent the development group reading a fresh or existing active file.
// Use the opened descriptor, not pathname-based chmod/chown.
func (w *boundedLogWriter) prepareDevelopmentLogFile(f *os.File, info os.FileInfo) error {
	stat, ok := info.Sys().(*syscall.Stat_t)
	if !ok || !info.Mode().IsRegular() || stat.Nlink != 1 {
		return fmt.Errorf("unsafe log file for permission repair: %s", w.path)
	}
	groupChanged := uint32(w.developmentGID) != stat.Gid
	if groupChanged {
		if err := f.Chown(-1, w.developmentGID); err != nil {
			return err
		}
	}
	if groupChanged || info.Mode().Perm() != 0640 {
		return f.Chmod(0640)
	}
	return nil
}

func (w *boundedLogWriter) closeFile() {
	if w.file != nil {
		_ = w.file.Close()
		w.file = nil
	}
}

func (w *boundedLogWriter) Close() {
	w.mu.Lock()
	defer w.mu.Unlock()
	w.closeFile()
}

// Pruning is performed only on open/rotation, not on every log message.
func (w *boundedLogWriter) prune() error {
	dir := filepath.Dir(w.path)
	entries, err := os.ReadDir(dir)
	if err != nil {
		return err
	}
	type archive struct {
		name     string
		size     int64
		modified time.Time
	}
	var archives []archive
	var total int64
	for _, entry := range entries {
		if !appLogArchive.MatchString(entry.Name()) || !entry.Type().IsRegular() {
			continue
		}
		info, err := entry.Info()
		if err != nil || !info.Mode().IsRegular() {
			continue
		}
		archives = append(archives, archive{entry.Name(), info.Size(), info.ModTime()})
		total += info.Size()
	}
	sort.Slice(archives, func(i, j int) bool {
		if archives[i].modified.Equal(archives[j].modified) {
			return archives[i].name < archives[j].name
		}
		return archives[i].modified.Before(archives[j].modified)
	})
	for len(archives) > w.maxArchives || total > w.maxArchiveBytes {
		oldest := archives[0]
		if err := os.Remove(filepath.Join(dir, oldest.name)); err != nil {
			return err
		}
		total -= oldest.size
		archives = archives[1:]
	}
	return nil
}

func (w *boundedLogWriter) open(now time.Time) error {
	dir := filepath.Dir(w.path)
	if err := os.MkdirAll(dir, 0750); err != nil {
		return err
	}
	repairPermissions := w.developmentGID >= 0
	if repairPermissions {
		if err := w.prepareDevelopmentLogDir(dir); err != nil {
			// Permission repair is best-effort; do not prevent startup or
			// discard log records merely because chown/chmod was denied.
			fmt.Fprintf(w.fallback, "[LOG-PERMISSIONS] directory access repair failed: %v\n", err)
			repairPermissions = false
		}
	}
	if info, err := os.Lstat(w.path); err == nil {
		if !info.Mode().IsRegular() {
			return fmt.Errorf("not a regular log file: %s", w.path)
		}
	} else if !os.IsNotExist(err) {
		return err
	}
	f, err := os.OpenFile(w.path, os.O_CREATE|os.O_WRONLY|os.O_APPEND|syscall.O_NOFOLLOW, 0640)
	if err != nil {
		return err
	}
	info, err := f.Stat()
	if err != nil {
		_ = f.Close()
		return err
	}
	if !info.Mode().IsRegular() {
		_ = f.Close()
		return fmt.Errorf("not a regular log file: %s", w.path)
	}
	if repairPermissions {
		if err := w.prepareDevelopmentLogFile(f, info); err != nil {
			fmt.Fprintf(w.fallback, "[LOG-PERMISSIONS] file access repair failed: %v\n", err)
		}
	}
	w.file, w.size = f, info.Size()
	w.day = now.Format("2006-01-02")
	if w.size > 0 {
		w.day = info.ModTime().In(now.Location()).Format("2006-01-02")
	}
	if err := w.prune(); err != nil {
		fmt.Fprintf(w.fallback, "[LOG-RETENTION] archive cleanup failed: %v\n", err)
	}
	return nil
}

func (w *boundedLogWriter) rotate(now time.Time) error {
	// Never overwrite an existing archive even if the clock moves backwards.
	archive := w.path + "." + now.Format("2006-01-02_15-04-05.000000000")
	if _, err := os.Lstat(archive); !os.IsNotExist(err) {
		return fmt.Errorf("log archive path unavailable: %s", archive)
	}
	w.closeFile()
	if err := os.Rename(w.path, archive); err != nil {
		return err
	}
	return w.open(now)
}

func (w *boundedLogWriter) fallbackWrite(p []byte, now time.Time, err error) (int, error) {
	w.closeFile()
	if !now.Before(w.retryAt) {
		fmt.Fprintf(w.fallback, "[LOG-RETENTION] file logging unavailable, using stderr: %v\n", err)
		w.retryAt = now.Add(30 * time.Second)
	}
	return w.fallback.Write(p)
}

func (w *boundedLogWriter) Write(p []byte) (int, error) {
	w.mu.Lock()
	defer w.mu.Unlock()
	now := w.now()
	if now.Before(w.retryAt) {
		return w.fallback.Write(p)
	}
	if w.file == nil {
		if err := w.open(now); err != nil {
			return w.fallbackWrite(p, now, err)
		}
	}
	if w.size > 0 && (w.day != now.Format("2006-01-02") || w.size+int64(len(p)) > w.maxBytes) {
		if err := w.rotate(now); err != nil {
			return w.fallbackWrite(p, now, err)
		}
	}
	n, err := w.file.Write(p)
	if n > 0 {
		w.day = now.Format("2006-01-02")
	}
	w.size += int64(n)
	if err != nil || n != len(p) {
		// Preserve the unwritten part in stderr rather than crashing Jamun.
		if err == nil {
			err = fmt.Errorf("short log write")
		}
		m, fallbackErr := w.fallbackWrite(p[n:], now, err)
		return n + m, fallbackErr
	}
	return n, nil
}

// Init initialize the logger and set the log level
func Init(logLevel string) {
	envSetting := settings.GetEnvSettings()
	build = envSetting.Mode

	log.SetFormatter(&logrus.TextFormatter{
		FullTimestamp:   true,
		TimestampFormat: "2006-01-02 15:04:05.000",
	})

	// Replace the output before closing the previous writer. Init is called
	// at startup; this also makes repeated test initialization safe.
	oldWriter := activeFileWriter
	activeFileWriter = nil
	if build != "debug" {
		activeFileWriter = newBoundedLogWriter(helper.AppendWDPath("/log/log.log"))
		log.SetOutput(activeFileWriter)
	} else {
		log.SetOutput(os.Stdout)
	}
	if oldWriter != nil {
		oldWriter.Close()
	}

	switch logLevel {
	case "DEBUG":
		log.SetLevel(logrus.DebugLevel)
	case "INFO":
		log.SetLevel(logrus.InfoLevel)
	case "TRACE":
		log.SetLevel(logrus.TraceLevel)
	case "ERROR":
		log.SetLevel(logrus.ErrorLevel)
	default:
		log.SetLevel(logrus.DebugLevel)
	}

}

func logger() *logrus.Entry {
	if build == "debug" {
		pc, file, line, ok := runtime.Caller(2)
		if !ok {
			panic("Could not get context info for logger!")
		}

		filename := file[strings.LastIndex(file, "/")+1:] + ":" + strconv.Itoa(line)
		funcname := runtime.FuncForPC(pc).Name()
		fn := funcname[strings.LastIndex(funcname, ".")+1:]
		return log.WithField("fn", fn).WithField("f", filename)
	}
	return logEntry
}

// Info info logging
func Info(args ...interface{}) {
	logger().Info(args...)
}

// Error error logging
func Error(args ...interface{}) {
	logger().Error(args...)
}

// Warn warning logging
func Warn(args ...interface{}) {
	logger().Warn(args...)
}

// DebugEnabled reports whether detailed diagnostics are enabled.
// TRACE includes DEBUG, so both diagnostic levels retain full detail.
func DebugEnabled() bool {
	return log.IsLevelEnabled(logrus.DebugLevel)
}

// Debug skips caller discovery and log entry construction when disabled.
func Debug(args ...interface{}) {
	if !DebugEnabled() {
		return
	}
	logger().Debug(args...)
}

// Debugf also avoids formatting the diagnostic when DEBUG is disabled.
func Debugf(format string, args ...interface{}) {
	if !DebugEnabled() {
		return
	}
	logger().Debugf(format, args...)
}

// Trace skips caller discovery and log entry construction when disabled.
func Trace(args ...interface{}) {
	if !log.IsLevelEnabled(logrus.TraceLevel) {
		return
	}
	logger().Trace(args...)
}

func Fatal(args ...interface{}) {
	logger().Fatal(args...)
}

// PrintStruct print struct with variable and value
func PrintStruct(args ...interface{}) {
	fmt.Printf("%+v\n", args)
}

// PrintOnSameLine repeat print on same line
func PrintOnSameLine(args ...interface{}) {
	//no same line printing in release mode
	if build == "debug" {
		fmt.Print("\033[G\033[K") // move the cursor left and clear the line
		fmt.Printf("%s\n", args)
		fmt.Print("\033[A") // move the cursor up
	}
}

// func createPretifier(f *runtime.Frame) (function string, file string) {
// 	pc, file, line, ok := runtime.Caller(6)
// 	if !ok {
// 		panic("Could not get context info for logger!")
// 	}

// 	filename := file[strings.LastIndex(file, "/")+1:] + ":" + strconv.Itoa(line)
// 	funcname := runtime.FuncForPC(pc).Name()
// 	fn := funcname[strings.LastIndex(funcname, ".")+1:]
// 	return fn, filename
// }
