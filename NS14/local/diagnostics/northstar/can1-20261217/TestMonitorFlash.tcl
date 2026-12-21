# 离线测试。只加载过程定义，不加载适配器配置或调用 init。
source ../MonitorFlash.tcl
set clockMs 24000
proc mrw {address} {
    global clockMs version fault events
    set a [expr {$address+0}]
    if {$a==0x5c001000} {return 0x10016483}
    if {$a==0x1ff1e800} {return [expr {$fault eq "board" ? 0 : 2228260}]}
    if {$a==0x1ff1e804} {return 825512201}
    if {$a==0x1ff1e808} {return 943141682}
    if {$a==0x08000000} {return [expr {$version eq "v4" ? 0x24002080 : 0x24002000}]}
    if {$a==0x08000004} {return [expr {$version eq "v4" ? 0x0800154d : 0x0800120d}]}
    if {$a==0x4000a018} {return 32}
    if {$a==0x4000a418 || $a==0x4000d418} {return 1}
    if {$a==0x4000a0cc && ($fault eq "pending" || ($fault eq "race" && $events eq "halt"))} {return 1}
    if {$a==0x58020c00} {return [expr {$fault eq "tx" ? 10 : 2}]}
    if {$a==0x58020c0c} {return 5}
    if {$a==0x58020800} {return 0x40000000}
    if {$a==0x58020810} {return [expr {$fault eq "power" ? 0 : 32768}]}
    if {$a==0x240003a8 && $version eq "v4"} {return 0x4e53444d}
    if {$a==0x240003b0 && $version eq "v4" && $fault eq "query"} {return 1}
    set delta [expr {$a-($version eq "v4" ? 0x24000428 : 0x24000390)}]
    if {$delta==0} {return 0x4e533031}
    if {$delta==8} {return 1}
    if {$delta==12} {incr clockMs; return $clockMs}
    if {$delta==20} {return 2}
    if {$delta==36} {return [expr {$fault eq "control" ? 0x200 : 0x201}]}
    if {$delta==64} {return 0x202}
    if {$delta==44 || $delta==72} {return $clockMs}
    if {$delta==52 || $delta==80} {return 8}
    if {$delta==56 || $delta==84} {return [expr {$fault eq "moving" ? 0x01000f67 : 0x0f67}]}
    return 0
}
proc read_memory {addr width n} {
    global fault
    upvar 1 expected mock
    if {$fault eq "image"} {return [lreplace $mock 3 3 999]}
    return $mock
}
proc halt {timeout} {global events; lappend events halt}
proc flash {action args} {global events; lappend events $action}
proc verify_image {args} {
    global fault events
    lappend events verify
    if {$fault eq "verify"} {error {bad image}}
}
proc reset {mode} {global events version wanted; lappend events reset-$mode; set version $wanted}
proc runCase {from to install fail expected fails} {
    global version fault events wanted
    set events {}
    set version $from
    set wanted $to
    set fault $fail
    set result [catch {monitorDownload $to $install} message]
    if {$result!=$fails || $events ne $expected} {
        error [format {FAILED %s %s %s | %s | %s} $from $to $fail $events $message]
    }
    echo [format {PASS %s %s %s | %s | %s} $from $to $fail $events $message]
}
runCase v4 v4 1 same {} 0
runCase v3 v4 0 check {} 0
foreach issue {board image power moving tx control query pending} {runCase v4 v3 1 $issue {} 1}
runCase v4 v3 1 race {halt} 1
runCase v4 v3 1 verify {halt probe erase_sector write_image verify} 1
runCase v3 v4 1 upgrade {halt probe erase_sector write_image verify reset-run} 0
runCase v4 v3 1 rollback {halt probe erase_sector write_image verify reset-run} 0
shutdown
