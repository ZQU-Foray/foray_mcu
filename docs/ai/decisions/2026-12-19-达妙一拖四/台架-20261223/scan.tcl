# 只听：暂停固件 3 s，数 FDCAN1 上各 ID 的帧数，然后复位运行。不发帧。
init
halt
set R 0x4000A000
set FIFO [expr {0x4000AC00 + ([read_memory [expr {$R + 0xA0}] 32 1] & 0xFFFC)}]
array set N {}
set t [ms]
while {[ms] - $t < 3000} {
  set s [read_memory [expr {$R + 0xA4}] 32 1]
  set n [expr {$s & 0x7f}]
  if {$n == 0} { continue }
  set gi [expr {($s >> 8) & 0x3f}]
  set size [expr {([read_memory [expr {$R + 0xA0}] 32 1] >> 16) & 0x7f}]
  for {set j 0} {$j < $n} {incr j} {
    set id [format %#05x [expr {([read_memory [expr {$FIFO + 16 * (($gi + $j) % $size)}] 32 1] >> 18) & 0x7ff}]]
    if {[info exists N($id)]} { incr N($id) } else { set N($id) 1 }
  }
  write_memory [expr {$R + 0xA8}] 32 [expr {($gi + $n - 1) % $size}]
}
foreach id [lsort [array names N]] { echo "N $id $N($id)" }
echo [format "E psr=%#x ecr=%#x" [read_memory [expr {$R + 0x44}] 32 1] [read_memory [expr {$R + 0x40}] 32 1]]
reset run
shutdown
