# Read-only board identity, Sector 0 dump, and passive CAN1 / SWD mailbox inspection.
# Does NOT halt, erase, write, or reset the MCU.
# Usage (on-site only after approval):
#   openocd -f flash/openocd/mc02_h7_horco_swd.cfg -c "set READBACK_PATH readback_sector0.bin; set READBACK_LEN 42780" -f flash/openocd/readback_verify.tcl

init
ns_verify_mc02_identity

set cccr1 [stm32h723.cpu0 read_memory 0x4000A018 32 1]
set gpc_odr [stm32h723.cpu0 read_memory 0x58020814 32 1]
set gpd_mod [stm32h723.cpu0 read_memory 0x58020C00 32 1]
echo [format "Passive Check: FDCAN1_CCCR=0x%08x GPIOC_ODR=0x%08x GPIOD_MODER_LOW=0x%x" $cccr1 $gpc_odr [expr {$gpd_mod & 0xF}]]

if {[info exists READBACK_PATH]} {
    if {![info exists READBACK_LEN]} {
        set READBACK_LEN 131072
    }
    dump_image $READBACK_PATH 0x08000000 $READBACK_LEN
    echo [format "Read back %d bytes from 0x08000000 to %s" $READBACK_LEN $READBACK_PATH]
}

shutdown
