# 仅由 FlashMonitor.py 加载。检查期间不向 CAN 写入数据，也不操作电源脚。
proc attachMonitor {} {
    uplevel #0 {source [find interface/cmsis-dap.cfg]}
    adapter serial be784c3e
    transport select swd
    gdb_port disabled
    tcl_port disabled
    telnet_port disabled
    uplevel #0 {source [find target/stm32h7x.cfg]}
    adapter speed 8000
    reset_config none
    init
}

proc checkWord {addr expected} {
    if {[mrw $addr] != $expected} {error [format {Unexpected state at 0x%08x} $addr]}
}

proc checkBlock {addr expected} {
    set length [llength $expected]
    set data [read_memory $addr 32 $length]
    if {[llength $data] != $length} {error {Short flash read}}
    foreach got $data want $expected {
        if {($got & 0xffffffff) != $want} {error {Unapproved running firmware}}
    }
}

proc monitorVersion {} {
    set stack [mrw 0x08000000]
    set entry [mrw 0x08000004]
    if {$stack == 0x24002000 && $entry == 0x0800120d} {return v3}
    if {$stack == 0x24002080 && $entry == 0x0800154d} {return v4}
    error {Unknown reset vector}
}

proc checkQuiet {version} {
    if {[monitorVersion] ne $version} {error {Unexpected firmware}}
    # CAN1 只监听，PD1 为上拉输入。轮电调在正常回报时也能通过。
    checkWord 0x4000a018 32
    checkWord 0x4000a418 1
    checkWord 0x4000d418 1
    foreach base {0x4000a000 0x4000a400 0x4000d400} {
        checkWord [expr {$base+0xcc}] 0
    }
    if {([mrw 0x58020c00] & 15) != 2 || ([mrw 0x58020c0c] & 12) != 4} {error {CAN TX connected}}
    if {([mrw 0x58020800] >> 30 & 3) != 1 || !([mrw 0x58020810] & 32768)} {error {5V enable low}}
    set watch 0x24000390
    if {$version eq "v4"} {
        set watch 0x24000428
        checkWord 0x240003a8 0x4e53444d
        checkWord 0x240003ac 0
        checkWord 0x240003b0 0
    }
    checkWord $watch 0x4e533031
    checkWord [expr {$watch+4}] 0
    checkWord [expr {$watch+8}] 1
    checkWord [expr {$watch+24}] 0
    set now [mrw [expr {$watch+12}]]
    set used [mrw [expr {$watch+20}]]
    if {$used>64} {error {Invalid CAN table}}
    for {set i 0} {$i<$used} {incr i} {
        set row [expr {$watch+36+$i*28}]
        set id [mrw $row]
        set age [expr {$now-[mrw [expr {$row+8}]]}]
        if {$id != 0x201 && $id != 0x202 && $age<1000} {error {Other active CAN traffic}}
        if {$age<1000} {
            checkWord [expr {$row+12}] 0
            checkWord [expr {$row+16}] 8
            if {([mrw [expr {$row+20}]] & 0xffff0000) != 0} {error {Wheel speed nonzero}}
        }
    }
    return $now
}

proc monitorDownload {wanted install} {
    checkWord 0x5c001000 0x10016483
    checkWord 0x1ff1e800 2228260
    checkWord 0x1ff1e804 825512201
    checkWord 0x1ff1e808 943141682
    set version [monitorVersion]
    set tick [checkQuiet $version]
    source $version.tcl
    sleep 60
    if {[checkQuiet $version] <= $tick} {error {Monitor not advancing}}
    if {$version eq $wanted} {echo {UNCHANGED: no halt, erase or reset}; return}
    if {!$install} {echo {CHECK ONLY: different approved monitor, no changes}; return}

    # 暂停而不做前置复位。复查发送脚及硬件队列，再擦写首扇区。
    halt 1000
    checkQuiet $version
    flash probe 0
    flash erase_sector 0 0 0
    flash write_image target.bin 0x08000000 bin
    verify_image target.bin 0x08000000 bin
    # 校验失败时不执行后面的复位。整次更新只有这里一次复位。
    reset run
    sleep 500
    checkQuiet $wanted
    checkWord 0x4000a0d8 0
    if {$wanted eq "v4"} {
        checkWord 0x240003b4 0
        checkWord 0x240003bc 0
    }
    echo {BOOT OK: 5V enable high, listen only, CAN TX disconnected}
}
