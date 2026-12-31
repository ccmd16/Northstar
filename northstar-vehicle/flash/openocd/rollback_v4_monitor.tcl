# Verified Rollback to Baseline v4-monitor.bin (42,780 bytes)
# SHA-256 must be verified by flash/flash_tool.py BEFORE invoking OpenOCD:
#   305f06e7b37a1d0604727ec6f027d17a5754d86fa1a1e604830f77fab4067623

if {![info exists V4_ROLLBACK_BIN]} {
    set V4_ROLLBACK_BIN "../northstar-handoff/recovery/v4-monitor.bin"
}
set v4_size [file size $V4_ROLLBACK_BIN]
if {$v4_size != 42780} {
    error [format "ABORT: Rollback binary %s size is %d (expected 42780 bytes)!" $V4_ROLLBACK_BIN $v4_size]
}

set IMAGE_BIN $V4_ROLLBACK_BIN
source [file join [file dirname [info script]] flash_sector0_verified.tcl]
