proc ns_check_idle {} {
  set tick [stm32h723.cpu0 read_memory 0x24002ba4 32 1]
  set rx [stm32h723.cpu0 read_memory 0x24002098 32 2]
  for {set k 0} {$k<3} {incr k} {
    set live [stm32h723.cpu0 read_memory 0x24002b20 32 33]
    set channels [stm32h723.cpu0 read_memory 0x24001e84 16 11]
    set hips [stm32h723.cpu0 read_memory 0x24001eb0 8 4]
    if {[lindex $live 0]!=0x4354524c || [lindex $live 1]!=0 || [lindex $live 17]!=0 || [lindex $live 18]!=13 || [lindex $live 31]!=0 || [lindex $live 32]!=0} {error "not disarmed in PREVIEW with zero output and missing drive feedback"}
    if {[lindex $channels 10]!=172 || [lindex $channels 4]!=191} {error "check CH11/CH5"}
    foreach v $hips {if {$v!=0} {error "hip enabled"}}
    if {[stm32h723.cpu0 read_memory 0x24002098 32 2] ne $rx} {error "CAN active"}
    if {$k<2} {sleep 190}
  }
  if {[stm32h723.cpu0 read_memory 0x24002ba4 32 1] <= $tick} {error "stalled clock"}
  echo "PASS lower PREVIEW with CH11=172, CH5=191, wheel output zero, hips off, no new CAN traffic"
}