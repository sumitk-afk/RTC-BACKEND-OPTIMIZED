package motordriver

import "EtherCAT/logger"

// The configured profile is the authority for supported startup operations.
// A failed configured write must not be treated as success. Unsupported optional
// objects must be excluded explicitly in the relevant drive profile (as is
// already done for Delta acceleration/deceleration), not ignored at runtime.
func configureDriver(device *MasterDevice) error {
	logger.Info("[STARTUP] phase=CONFIGURE axis=", device.Name)
	return startupSDOOperation(device, "configure", false)
}
