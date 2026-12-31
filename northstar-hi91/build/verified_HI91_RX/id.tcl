proc ns_check_lower {} {
    ns_verify_mc02_identity
    set ids [stm32h723.cpu0 read_memory 0x1ff1e800 32 3]
    set idx 0
    foreach word {0x00220024 0x31345109 0x38373332} {
        if {[lindex $ids $idx] != $word} {error "lower MCU UID mismatch"}
        incr idx
    }
    if {$idx != 3} { error "expected three UID words" }
    echo "PASS lower UID"
}
