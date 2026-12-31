# Sector-0-Only Verified Flash Procedure for DM-MC02-H7 (STM32H723VGT6)
# Preserves Sectors 1..7 (calibration & historical partitions).
# Preconditions before on-site execution:
#   1. Actuator 24V power physically isolated, chassis supported on fixture, MCU independently powered.
#   2. Current onboard image read back and archived first via readback_verify.tcl.
#   3. IMAGE_BIN size strictly <= 131072 bytes (128 KiB Sector 0).

if {![info exists IMAGE_BIN]} {
    error "ABORT: IMAGE_BIN variable is required."
}
set img_size [file size $IMAGE_BIN]
if {$img_size <= 0 || $img_size > 131072} {
    error [format "ABORT: Image %s (%d bytes) exceeds 128 KiB Sector 0 boundary! Expanding erase range is forbidden." $IMAGE_BIN $img_size]
}

init
ns_check_lower
ns_check_idle
reset halt
ns_check_lower
verify_image pre.bin 0x08000000 bin
echo "PASS sector 0 identical to saved image before update"

# Erase and write ONLY Bank 0 Sector 0 (0x08000000..0x0801FFFF)
flash erase_sector 0 0 0
flash write_image $IMAGE_BIN 0x08000000 bin

# Byte-for-byte readback verification BEFORE reset
verify_image $IMAGE_BIN 0x08000000 bin
echo [format "PASS: Verified %d bytes at 0x08000000 (Sector 0 only). Issuing reset run." $img_size]

dump_image post.bin 0x08000000 131072
reset run
shutdown
