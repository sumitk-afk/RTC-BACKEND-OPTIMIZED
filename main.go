package main

/*
#cgo CFLAGS: -g -Wall -I/opt/etherlab/include
#cgo LDFLAGS: -L${SRCDIR} -lethercatinterface
*/
import "C"
import (
	"EtherCAT/channels"
	"EtherCAT/cmmlink"
	socket "EtherCAT/clientcommunication"
	"EtherCAT/constants"
	executors "EtherCAT/executors"
	"EtherCAT/helper"
	"EtherCAT/hotspot"
	"EtherCAT/licensechecker"
	"EtherCAT/logger"

	"runtime"
	motor "EtherCAT/motordriver"
	statusnotifier "EtherCAT/motordriver/statusnotifier"
	"EtherCAT/restapi"
	settings "EtherCAT/settings"
	"EtherCAT/systemupdate"
	"EtherCAT/tunnel"

	//"EtherCAT/ren"
	"EtherCAT/serialtest"
	"EtherCAT/webserver"
	"bytes"
	"fmt"
	_ "net/http/pprof"
	"time"

	//"net/http"
	//"log"
	gpiohandler "EtherCAT/gpiohandle"
	"os"
	"os/exec"
	"os/signal"
	"strings"
	"sync/atomic"
	"syscall"

	//"encoding/binary"
	"text/tabwriter"
)

// Version of the program
var Version = constants.SystemVersion

// RelChannel release channel of the program
var RelChannel = "v1"

// LogLevel tells what level of logs should be logged
var LogLevel = "TRACE"

var BuildTime string

var wait chan bool

func main() {
	nativePDOTest := len(os.Args) > 1 && strings.EqualFold(os.Args[1], "--native-pdo-test")
	if nativePDOTest && len(os.Args) != 2 {
		fmt.Fprintln(os.Stderr, "usage: jamun --native-pdo-test (no additional arguments)")
		os.Exit(2)
	}
	envSetting := settings.GetEnvSettings()
	LogLevel = envSetting.LogLevel
	RelChannel = envSetting.ReleaseChannel
	logger.Init(LogLevel)
	// ---- RS232: restore persisted toggle state on boot ----
	rsData, loadErr := settings.LoadRS232Data()
	if loadErr != nil {
		logger.Error("Failed to load RS232 status from disk:", loadErr)
	} else {
		if rsData == "1" {
			executors.SetRS232Enabled(true)
			logger.Info("RS232 status restored: 1 (ENABLED)")
		} else {
			executors.SetRS232Enabled(false)
			logger.Info("RS232 status restored: 0 (DISABLED)")
		}
	}

	if !nativePDOTest && len(os.Args) > 1 {
		sysArg := strings.ToLower(os.Args[1])
		exit := processSytemParm(sysArg)
		if exit {
			return
		}
	}

	logger.Info("-------------------------------------------------------------------------------------")
	logger.Info("Starting Ethercat Driver Controller ...")
	logger.Info("Version:", Version)
	logger.Info("Build time:", BuildTime)
	logger.Info("Release channel:", RelChannel)
	logger.Info("Log level: ", LogLevel)

	if !nativePDOTest && envSetting.HotSpotOnStart {
		logger.Info("starting hotspot")
		h := hotspot.NewHotspot()
		h.Create()
	}
	setupCloseHandler(nativePDOTest)

	if err := settings.LoadDriverSettings(); err != nil {
		logger.Warn("[STARTUP] driver settings read warning: ", err)
		if len(settings.GetAllSettings()) == 0 {
			os.Exit(1)
		}
	}
	logger.Info("loaded driver settings")

	// Reuse the Phase 1 admission epoch, without launching a reset worker.
	// Reject queued motion throughout initialization, including from a
	// reconnecting UI. The gate remains closed on any startup failure.
	if !channels.BeginReset() {
		logger.Error("[STARTUP] could not close command admission")
		os.Exit(1)
	}
	// A blocking native mailbox/activation call can outlive Go's polling
	// deadlines. The installed service will restart the process if startup
	// itself stalls. Keep admission closed throughout that failure.
	var startupDone atomic.Bool
	startupWatchdog := time.AfterFunc(90*time.Second, func() {
		if startupDone.CompareAndSwap(false, true) {
			logger.Error("[STARTUP] watchdog timeout (90s); restarting process with motion admission closed")
			os.Exit(1)
		}
	})
	if !nativePDOTest {
		go socket.Start()
	}

	licErr := licensechecker.CheckLicense(true)
	if licErr != nil {
		logger.Error(licErr)
		os.Exit(1)
	}

	if nativePDOTest {
		logger.Info("[PDO-NATIVE] test-only CLI: frontend, motion, CMM, RS232, ECS, BPF and GPIO listeners not started")
		if err := motor.InitNativePDOTest(); err != nil {
			logger.Error("[PDO-NATIVE] startup failed: ", err)
			os.Exit(1)
		}
		if !startupDone.CompareAndSwap(false, true) {
			os.Exit(1)
		}
		startupWatchdog.Stop()
		if os.Getenv("JAMUN_NATIVE_TEST_GC_STRESS") == "1" {
			logger.Info("[PDO-NATIVE] diagnostic GC stress enabled: runtime.GC every 10s")
			go func() {
				ticker := time.NewTicker(10 * time.Second)
				defer ticker.Stop()
				for range ticker.C {
					logger.Info("[PDO-NATIVE] requesting diagnostic GC")
					runtime.GC()
				}
			}()
		}
		// Do NOT EndReset: admission remains closed for this whole process.
		// Normal signal handler owns requested shutdown. Unexpected native
		// exit is handled here so a dead test cannot appear healthy.
		err := <-motor.NativePDOTestFailure()
		logger.Error("[PDO-NATIVE] ", err)
		motor.StopPDOCyclic()
		os.Exit(1)
	}

	execErr := executors.Initialize()

	if execErr != nil {
		logger.Error(execErr)
		logger.Error("Exiting the system ...........")
		os.Exit(1)
	}

	// BPF poller runs its GM file through the executor. Must be registered
	// before InitMaster(), which starts the BPF poller.
	channels.RegisterRunProgramFunc(executors.RunCodeFile)

	err := motor.InitMaster()
	if err != nil {
		logger.Error("EtherCAT initialization failed:", err)
		logger.Error("Exiting Jamun so systemd can retry EtherCAT initialization")
		os.Exit(1)
	}

	if !startupDone.CompareAndSwap(false, true) {
		os.Exit(1)
	}
	startupWatchdog.Stop()
	channels.EndReset()
	logger.Info("[STARTUP] motion admission open; normal drive fault and motion interlocks apply")

	// FIN / ALM to the CNC through Pi GPIO (optional, see envconfig.yaml).
	if envSetting.GPIOOutputsEnabled {
		startGPIOOutputs(envSetting)
	}

	w := webserver.NewWebUI()
	go w.Start(envSetting.UIVer)

	a := restapi.NewApi()
	go a.Start()
	go systemupdate.CheckRollbackSuccess()
	go runStartScript()

	// Start the RS-232 listener without blocking GPIO startup or shutdown handling.
	go serialtest.StartSerialListener()

	// Start the CMM Ethernet API listener (192.168.2.10:5100).
	go cmmlink.Start()

	// 🔹 START GPIO HANDLER HERE (only when the machine has GPIO buttons).
	// Unused, unconnected inputs must not be read: the first reading fired a
	// fake "Stop Jog" at every start-up, and a floating pin could start a jog,
	// a zero reference or a program.
	if envSetting.GPIOInputsEnabled {
		go startGPIOHandler()
	} else {
		logger.Info("[GPIO] Inputs disabled (gpio_inputs_enabled: false) — jog/zero-ref/program buttons not read")
	}

	// BPF Modbus poller is started inside motor.InitMaster() via initListeners()
	// No separate startModbusHandler needed here.

	//wait for done signal from closeHandler
	<-wait
}

func processSytemParm(sysParm string) bool {
	if sysParm == "-h" {
		w := tabwriter.NewWriter(os.Stdout, 1, 1, 1, ' ', 0)
		fmt.Fprintln(w, "-v\t", "Display version and other environment settings")
		fmt.Fprintln(w, "-s\t", "Check for system update and download if any update available")
		fmt.Fprintln(w, "-u\t", "Update the system to latest version")
		fmt.Fprintln(w, "-c\t", "Remove log, license and backup files")
		fmt.Fprintln(w, "-l\t", "Download license file")
		fmt.Fprintln(w, "--hotspot-down\t", "Kill hotspot")
		fmt.Fprintln(w, "--hotspot-up\t", "Create hotspot")
		fmt.Fprintln(w, "--tunnel-up\t", "Create remote tunnel")
		fmt.Fprintln(w, "--tunnel-down\t", "Stop remote tunnel")
		fmt.Fprintln(w, "--pdo-pos\t", "Print drive position using TxPDO (0x6064:0) without altering normal flow")
		fmt.Fprintln(w, "--scan-bus\t", "Scan EtherCAT bus and print device-configuration.yml template for each discovered slave")
		w.Flush()
		return true
	} else if sysParm == "-v" {
		s, _ := helper.ReadSerialNumber()
		w := tabwriter.NewWriter(os.Stdout, 1, 1, 1, ' ', 0)
		fmt.Fprintln(w, "Version\t:", Version)
		fmt.Fprintln(w, "Release channel\t:", RelChannel)
		fmt.Fprintln(w, "Loglevel\t:", LogLevel)
		fmt.Fprintln(w, "Serial#\t:", s)
		w.Flush()
		return true
	} else if sysParm == "-s" {
		systemupdate.CheckforUpdates(false)
		return true
	} else if sysParm == "-u" {
		systemupdate.PerformSystemUpdate(false)
		return true
	} else if sysParm == "-l" {
		os.Remove(helper.AppendWDPath("/license.key"))
		os.Remove(helper.AppendWDPath("/license.lic"))
		licErr := licensechecker.CheckLicense(true)
		if licErr != nil {
			logger.Error(licErr)
		}
		return true
	} else if sysParm == "-c" {
		fmt.Println("Starting file cleanup...")
		fmt.Println("Remove log files")
		os.RemoveAll(helper.AppendWDPath("/log"))
		fmt.Println("Remove license file")
		os.Remove(helper.AppendWDPath("/license.key"))
		os.Remove(helper.AppendWDPath("/license.lic"))
		fmt.Println("Remove system backup files")
		os.RemoveAll("/home/pi/jamun_backup")
		fmt.Println("File cleanup completed")
		return true
	} else if sysParm == "--hotspot-down" {
		h := hotspot.NewHotspot()
		h.Kill()
		return true
	} else if sysParm == "--hotspot-up" {
		h := hotspot.NewHotspot()
		h.Create()
		return true
	} else if sysParm == "--tunnel-up" {
		t := tunnel.NewTunnel()
		u, err := t.StartHTTP()
		if err != nil {
			logger.Error(err)
		} else {
			logger.Info("Remote access url", u)
		}
		return true
	} else if sysParm == "--tunnel-down" {
		t := tunnel.NewTunnel()
		t.Stop()
		return true
	} else if sysParm == "--pdo-pos" {
		logger.Info("PDO position is printed automatically during runtime now (integrated mode).")
		return true
	} else if sysParm == "--scan-bus" {
		motor.RunBusScan()
		return true
	}
	return false
}

func setupCloseHandler(nativePDOTest bool) {
	c := make(chan os.Signal, 1)
	wait = make(chan bool, 1)
	// SIGINT: Ctrl+C, SIGTERM: service/process stop, SIGHUP: terminal/VS Code close.
	signal.Notify(c, os.Interrupt, syscall.SIGTERM, syscall.SIGHUP)
	logger.Info("[LIFECYCLE] shutdown handler v3 active (SIGINT/SIGTERM/SIGHUP)")

	go func() {
		sig := <-c
		logger.Info("[LIFECYCLE] v3 received signal:", sig, "starting full shutdown...")
		signal.Stop(c)
		if !nativePDOTest {
			gpioOutputsSafeState()
			motor.StopBPFPoller()
		}

		shutdownDone := make(chan struct{})
		go func() {
			// Stop every high-level listener before releasing the EtherCAT
			// master. Calling ShutdownMasters directly leaves I/O/ECS workers
			// alive and they can repeatedly issue SDO reads against a released
			// master ("Bad file descriptor") while the process is exiting.
			if nativePDOTest {
				motor.StopPDOCyclic()
			} else {
				motor.StopSystem()
			}
			close(shutdownDone)
		}()

		select {
		case <-shutdownDone:
			if nativePDOTest {
				logger.Info("[PDO-NATIVE] diagnostic shutdown returned; see final feedback and master release logs")
			} else {
				logger.Info("Graceful hardware shutdown complete.")
			}
		case <-time.After(4 * time.Second):
			logger.Warn("Shutdown timed out; exiting without concurrent master release")
		}

		logger.Info("Exiting the application")
		// Cleanup has completed (or hit its bounded timeout). Exit explicitly
		// so a cgo/C worker cannot keep the make/VS Code terminal attached.
		os.Exit(0)
	}()
}

func runStartScript() {
	c := exec.Command("/bin/sh", helper.AppendWDPath("/scripts/start.sh"))
	stderr := &bytes.Buffer{}
	stdout := &bytes.Buffer{}
	c.Stderr = stderr
	c.Stdout = stdout
	if err := c.Run(); err != nil {
		logger.Error(err)
		logger.Error("error opening ui in kiosk mode")
	}
}

func startGPIOHandler() {
	cfg := gpiohandler.Config{
		InputPins:  []int{17, 22, 23},
		OutputPins: []int{},
		OnInputChange: func(pin, state int) {
			switch pin {
			case 17:
				if state == 1 {
					logger.Info("[GPIO] Start Jog")
					channels.DriverActionChannel <- channels.DriverAction{
						Action:    "MANUAL_JOG",
						Direction: 1,
					}
				} else {
					logger.Info("[GPIO] Stop Jog")
					channels.DriverActionChannel <- channels.DriverAction{
						Action: "STOP_JOG",
					}
				}

			case 22:
				if state == 1 {
					logger.Info("[GPIO] Zero reference triggered by hardware")
					channels.DriverActionChannel <- channels.DriverAction{
						Action: "ZERO_REF",
					}
				}

			case 23:
				if state == 1 {
					logger.Warn("[GPIO] Stopping program before EXECUTION...")
					channels.WriteCommandExecInput("stop_prog_exec", "")
					executors.ResetExecutingProgram()
					time.Sleep(1 * time.Second)

					motor.RefreshCurrentPosition()

					filePath := helper.GetCodeFilePath() + "/FILES"
					logger.Info("[GPIO] Executing program file:", filePath)

					go func() {
						err := executors.RunCodeFile(filePath)
						if err != nil {
							logger.Error("GPIO program execution failed:", err)
						}
					}()
				} else {
					logger.Info("[GPIO] Program button released (GPIO 23 LOW)")
				}
			}
		},
	}

	handler, err := gpiohandler.New(cfg)
	if err != nil {
		logger.Error("GPIO init failed:", err)
		return
	}
	handler.Start()
}

// gpioOutputsSafeState puts the GPIO outputs in their safe state on exit:
// FIN off, ALM showing "alarm". Set by startGPIOOutputs.
var gpioOutputsSafeState = func() {}

// startGPIOOutputs drives FIN and ALM to the CNC from Pi GPIO pins through an
// external relay / opto module, instead of (in addition to) the drive's
// outputs. The drive outputs keep working, so turning this off in
// envconfig.yaml restores the old behaviour.
func startGPIOOutputs(env settings.EnvironmentSettings) {
	var pins []int
	if env.GPIOFinPin >= 0 {
		pins = append(pins, env.GPIOFinPin)
	}
	if env.GPIOAlmPin >= 0 {
		pins = append(pins, env.GPIOAlmPin)
	}
	if env.GPIOUnclampPin >= 0 {
		pins = append(pins, env.GPIOUnclampPin)
	}
	if len(pins) == 0 {
		logger.Warn("[GPIO-OUT] enabled but no FIN/ALM/UNCLAMP pin configured")
		return
	}
	// GPIO 17, 22 and 23 are the button inputs when gpio_inputs_enabled is on.
	if env.GPIOInputsEnabled {
		for _, p := range pins {
			if p == 17 || p == 22 || p == 23 {
				logger.Error("[GPIO-OUT] GPIO ", p, " is also a button input (gpio_inputs_enabled: true)")
				statusnotifier.Alarm(fmt.Sprintf("GPIO %d used as output and as button input - fix envconfig.yaml", p))
				return
			}
		}
	}
	// Claim every output in its OFF state: for active-LOW boards that is HIGH.
	h, err := gpiohandler.New(gpiohandler.Config{
		OutputPins:        pins,
		OutputInitialHigh: env.GPIOOutputsActiveLow,
	})
	if err == nil {
		for _, p := range pins {
			if !h.HasOutput(p) {
				err = fmt.Errorf("GPIO %d could not be claimed", p)
			}
		}
	}
	if err != nil {
		logger.Error("[GPIO-OUT] FIN/ALM outputs not available: ", err)
		statusnotifier.Alarm("GPIO outputs (FIN/ALM) could not be started - check gpio settings in envconfig.yaml")
		return
	}

	level := func(on bool) bool { return on != env.GPIOOutputsActiveLow }
	var fin func(bool)
	if env.GPIOFinPin >= 0 {
		pin := env.GPIOFinPin
		fin = func(on bool) { h.SetOutput(pin, level(on)) }
	}
	var alm func(bool)
	almOnWhenHealthy := env.GPIOAlmOnWhenHealthy
	almSource := "gpio_alm_on_when_healthy"
	if env.GPIOAlmFollowDrive {
		// Copy the drive ALM ("set brake") exactly: same polarity.
		if v, ok := motor.DriveAlarmOnWhenHealthy(); ok {
			almOnWhenHealthy, almSource = v, "drive alarm-output-on-when-healthy"
		} else {
			logger.Warn("[GPIO-OUT] no drive ALM output configured - ALM relay uses gpio_alm_on_when_healthy")
		}
	}
	if env.GPIOAlmPin >= 0 {
		pin := env.GPIOAlmPin
		alm = func(alarm bool) {
			on := alarm
			if almOnWhenHealthy {
				on = !alarm // relay ON while healthy, drops on alarm
			}
			h.SetOutput(pin, level(on))
		}
	}
	motor.SetExternalOutputs(fin, alm)
	var unclamp func(bool)
	if env.GPIOUnclampPin >= 0 {
		pin := env.GPIOUnclampPin
		unclamp = func(on bool) { h.SetOutput(pin, level(on)) }
		// Starts OFF (clamped); ON only while servo on + declamp commanded.
		motor.SetExternalUnclamp(unclamp)
	}
	gpioOutputsSafeState = func() {
		motor.SetExternalUnclamp(nil)
		motor.SetExternalOutputs(nil, nil)
		if unclamp != nil {
			unclamp(false) // clamp
		}
		if fin != nil {
			fin(false)
		}
		if alm != nil {
			alm(true)
		}
		// Leave the pins as inputs pulled to the relay board's OFF level, so
		// the relays stay off after the program has exited.
		h.ReleaseOutputsSafe(env.GPIOOutputsActiveLow)
		logger.Info("[GPIO-OUT] UNCLAMP off, FIN off, ALM in alarm state, GPIO released in OFF state")
	}
	logger.Info(fmt.Sprintf("[GPIO-OUT] copying drive outputs: FIN on GPIO %d, ALM on GPIO %d, UNCLAMP on GPIO %d, active-low=%t, ALM on-when-healthy=%t (from %s)",
		env.GPIOFinPin, env.GPIOAlmPin, env.GPIOUnclampPin, env.GPIOOutputsActiveLow, almOnWhenHealthy, almSource))
}
