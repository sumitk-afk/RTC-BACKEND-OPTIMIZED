package motordriver

import (
	"strings"
	"testing"

	ethercatDevice "EtherCAT/ethercatdevicedatatypes"
)

func TestStartupStatusRequiresRealPDSState(t *testing.T) {
	for _, tc := range []struct {
		sw uint16
		known, held, enabled bool
	}{
		{0x0000, false, false, false},
		{0x0040, true, true, false},
		{0x0631, true, true, false},
		{0x0633, true, false, false},
		{0x0637, true, false, true},
		{0x0698, true, true, true}, // fault: communication only, no motion
		{0x000F, false, false, false}, // fault reaction: wait for stable fault
		{0x0007, true, false, false}, // quick stop active
	} {
		if got := startupStatusKnown(tc.sw); got != tc.known {
			t.Errorf("sw=0x%04X known=%v want %v", tc.sw, got, tc.known)
		}
		if got := startupPDOStateOK(tc.sw, true); got != tc.held {
			t.Errorf("sw=0x%04X held=%v want %v", tc.sw, got, tc.held)
		}
		if got := startupPDOStateOK(tc.sw, false); got != tc.enabled {
			t.Errorf("sw=0x%04X enabled/observable=%v want %v", tc.sw, got, tc.enabled)
		}
	}
}

func TestStartupBusWaitsForEachConfiguredAxis(t *testing.T) {
	configured := []ethercatDevice.Device{
		{Name: "A", ID: 0, DriveType: "auto"},
		{Name: "B", ID: 2, VendorID: 0x66F, ProductCode: 0x60380009},
	}
	a := SlaveOnBus{Position: 0, VendorID: 0x66F, ProductCode: 0x60380008}
	b := SlaveOnBus{Position: 2, VendorID: 0x66F, ProductCode: 0x60380009}
	if err := startupBusMatches([]SlaveOnBus{a}, configured); err == nil || !strings.Contains(err.Error(), "axis B") {
		t.Fatalf("missing second axis admitted: %v", err)
	}
	wrong := b
	wrong.ProductCode++
	if err := startupBusMatches([]SlaveOnBus{a, wrong}, configured); err == nil {
		t.Fatal("wrong drive identity admitted")
	}
	if err := startupBusMatches([]SlaveOnBus{b, a}, configured); err != nil {
		t.Fatalf("valid positions rejected: %v", err)
	}
}

func TestStartupFaultResetPolicy(t *testing.T) {
	for _, tc := range []struct {
		drive string
		code int
		want bool
	}{
		{"a6_minas", 11, true},
		{"a6_minas", 12, true},
		{"a6_minas", 13, true},
		{"a6_minas", 80, true},
		{"a6_minas", 81, true},
		{"a6_minas", 0xFF51, true},
		{"a6_minas", 0xA000, true},
		{"a6_minas", 40, false},
		{"a6_minas", 42, false},
		{"a6_minas", 87, false},
		{"a6_minas", 85, false},
		{"a6_minas", 88, false},
		{"a6_minas", 0, false},
		{"a6_minas", 0xFF00, false},
		{"a6_minas", -1, false},
		{"a6_minas", 0x1000B, false},
		{"sd710", 81, false},
		{"delta_asda2e", 12, false},
		{"auto", 11, false},
	} {
		if got := startupFaultResetEligible(tc.drive, tc.code); got != tc.want {
			t.Errorf("drive=%s code=0x%X eligible=%v want %v", tc.drive, tc.code, got, tc.want)
		}
	}
}

func TestStartupFaultResetInputInterlocks(t *testing.T) {
	for _, tc := range []struct {
		di   uint32
		want bool
	}{
		{0x16, true},
		{0xFFFFFFFF, true},
		{0x00, false},
		{0x06, false}, // ALMIN asserted
		{0x14, false}, // POT asserted
		{0x12, false}, // NOT asserted
	} {
		if got := startupA6ResetInputsClear(tc.di); got != tc.want {
			t.Errorf("di=0x%08X clear=%v want %v", tc.di, got, tc.want)
		}
	}
}
