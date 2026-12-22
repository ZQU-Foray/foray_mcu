adapter speed 4000
init
halt
set t0 [ms]
array set L {}
array set C {}
proc now {} { global t0; return [expr {[ms] - $t0}] }
proc iabs {x} { if {$x < 0} { return [expr {-$x}] }; return $x }
proc s16 {v} { if {$v > 32767} { return [expr {$v - 65536}] }; return $v }
proc rx {} {
  global L C
  set s [read_memory 0x4000A0A4 32 1]
  set n [expr {$s & 0x7f}]
  if {$n == 0} { return }
  set gi [expr {($s >> 8) & 0x3f}]
  set first [expr {16 - $gi}]
  if {$first > $n} { set first $n }
  set w [read_memory [expr {0x4000AC0C + 16 * $gi}] 32 [expr {4 * $first}]]
  if {$n > $first} { set w [concat $w [read_memory 0x4000AC0C 32 [expr {4 * ($n - $first)}]]] }
  for {set j 0} {$j < $n} {incr j} {
    set h [lindex $w [expr {4 * $j}]]
    set a [lindex $w [expr {4 * $j + 2}]]
    set b [lindex $w [expr {4 * $j + 3}]]
    set id [expr {($h >> 18) & 0x7ff}]
    set ang [expr {(($a & 0xff) << 8) | (($a >> 8) & 0xff)}]
    set rpm [s16 [expr {((($a >> 16) & 0xff) << 8) | (($a >> 24) & 0xff)}]]
    set cur [s16 [expr {(($b & 0xff) << 8) | (($b >> 8) & 0xff)}]]
    set L($id) [list $ang $rpm $cur [expr {($b >> 16) & 0xff}] [expr {($b >> 24) & 0xff}]]
    global WATCH TAG
    if {$id == $WATCH} { echo "F $TAG [expr {[lindex $w [expr {4 * $j + 1}]] & 0xffff}] $ang $rpm $cur [expr {($b >> 24) & 0xff}]" }
    if {[info exists C($id)]} { incr C($id) } else { set C($id) 1 }
  }
  write_memory 0x4000A0A8 32 [expr {($gi + $n - 1) % 16}]
}
proc sendraw {b} {
  set s [read_memory 0x4000A0C4 32 1]
  if {($s >> 21) & 1} { return 0 }
  set p [expr {($s >> 16) & 31}]
  set w2 [expr {[lindex $b 0] | ([lindex $b 1] << 8) | ([lindex $b 2] << 16) | ([lindex $b 3] << 24)}]
  set w3 [expr {[lindex $b 4] | ([lindex $b 5] << 8) | ([lindex $b 6] << 16) | ([lindex $b 7] << 24)}]
  write_memory [expr {0x4000AD0C + 16 * $p}] 32 [list [expr {0x3FE << 18}] 0x00080000 $w2 $w3]
  write_memory 0x4000A0D0 32 [expr {1 << $p}]
  return 1
}
proc sendcur {vals} {
  set s [read_memory 0x4000A0C4 32 1]
  if {($s >> 21) & 1} { return 0 }
  set p [expr {($s >> 16) & 31}]
  set b {}
  foreach v $vals { set u [expr {$v & 0xffff}]; lappend b [expr {$u & 0xff}] [expr {$u >> 8}] }
  set w2 [expr {[lindex $b 0] | ([lindex $b 1] << 8) | ([lindex $b 2] << 16) | ([lindex $b 3] << 24)}]
  set w3 [expr {[lindex $b 4] | ([lindex $b 5] << 8) | ([lindex $b 6] << 16) | ([lindex $b 7] << 24)}]
  write_memory [expr {0x4000AD0C + 16 * $p}] 32 [list [expr {0x3FE << 18}] 0x00080000 $w2 $w3]
  write_memory 0x4000A0D0 32 [expr {1 << $p}]
  return 1
}
proc rep {tag} {
  global L C
  set line "R $tag [now]"
  foreach id [lsort [array names L]] { append line " $id:[join $L($id) ,]:$C($id)" }
  echo $line
}
proc zeros {dur} { set t [ms]; while {[ms] - $t < $dur} { sendcur {0 0 0 0}; rx } }
proc vec {m v} { set l {0 0 0 0}; lset l [expr {$m - 1}] $v; return $l }
proc track {id} {
  global L prev acc
  set a [lindex $L($id) 0]
  set d [expr {$a - $prev}]
  if {$d > 4096} { incr d -8192 }
  if {$d < -4096} { incr d 8192 }
  incr acc $d
  set prev $a
}



set WATCH 0
set TAG none
proc lost {} { set ir [read_memory 0x4000A050 32 1]; write_memory 0x4000A050 32 0x8; return [expr {($ir >> 3) & 1}] }
proc pulse {m cur {dur 20}} {
  global L WATCH TAG
  set id [expr {0x300 + $m}]
  set WATCH 0
  zeros 200
  lost
  set WATCH $id
  set TAG "P$m:$cur:on"
  set t [ms]; set last -100; set why time; set a0 [lindex $L($id) 0]
  while {[ms] - $t < $dur} {
    if {[ms] - $last >= 4} { sendcur [vec $m $cur]; set last [ms] }
    rx
    set d [expr {[lindex $L($id) 0] - $a0}]
    if {$d > 4096} { incr d -8192 }; if {$d < -4096} { incr d 8192 }
    if {[iabs [lindex $L($id) 1]] > 15000 || [iabs $d] > 3000} { set why abort; break }
  }
  sendcur {0 0 0 0}
  set TAG "P$m:$cur:coast"
  set t2 [ms]; set last [ms]
  while {[ms] - $t2 < 300} {
    if {[ms] - $last >= 4} { sendcur {0 0 0 0}; set last [ms] }
    rx
  }
  set WATCH 0
  echo "P $m cur=$cur why=$why on_ms=[expr {$t2 - $t}] lost=[lost]"
}
if {[catch {
  echo "TSCC [read_memory 0x4000A020 32 1] TSCV1 [read_memory 0x4000A024 32 1]"
  sleep 5
  echo "TSCV2 [read_memory 0x4000A024 32 1]"
  foreach m {1 2} { pulse $m 500 60; pulse $m -500 60 }
} err]} { echo "ERR $err"; catch {zeros 200} }
echo "E ECR [read_memory 0x4000A040 32 1] PSR [read_memory 0x4000A044 32 1]"
resume
echo "RUN [stm32h7x.cpu0 curstate]"
shutdown
