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
    if {[info exists C($id)]} { incr C($id) } else { set C($id) 1 }
  }
  write_memory 0x4000A0A8 32 [expr {($gi + $n - 1) % 16}]
}
proc sendcur {vals} {
  set s [read_memory 0x4000A0C4 32 1]
  if {($s >> 21) & 1} { return 0 }
  set p [expr {($s >> 16) & 31}]
  set b {}
  foreach v $vals { set u [expr {$v & 0xffff}]; lappend b [expr {$u >> 8}] [expr {$u & 0xff}] }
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
proc phaseA {} {
  global C
  set t [ms]; while {[ms] - $t < 1500} { rx }
  rep A-idle
  zeros 150
  rep A-on
  set t [ms]
  while {[ms] - $t < 4000} { rx; rep A-off }
}
proc phaseB {m rpmmax angmax} {
  global L C prev acc
  set id [expr {0x300 + $m}]
  zeros 100
  set c0 0
  if {[info exists C($id)]} { set c0 $C($id) }
  zeros 100
  set nb [expr {[info exists C($id)] ? $C($id) - $c0 : 0}]
  if {$nb < 20} { echo "B$m SKIP 基线 100 ms 只有 $nb 帧反馈"; return }
  set prev [lindex $L($id) 0]; set acc 0
  foreach cur {300 600 1000} {
    set t [ms]; set why time; set c1 $C($id)
    while {[ms] - $t < 400} {
      sendcur [vec $m $cur]; rx; track $id
      rep "B$m-drive-$cur acc=$acc"
      if {[iabs [lindex $L($id) 1]] > $rpmmax} { set why rpm; break }
      if {[iabs $acc] > $angmax} { set why ang; break }
    }
    echo "B$m driveend cur=$cur why=$why acc=$acc frames=[expr {$C($id) - $c1}] ms=[expr {[ms] - $t}]"
    if {[iabs $acc] > 200 || $why ne "time"} { break }
  }
  set t [ms]; set why time
  while {[ms] - $t < 2000} {
    rx; track $id
    rep "B$m-off acc=$acc"
    if {[iabs [lindex $L($id) 1]] > $rpmmax} { set why rpm; break }
  }
  echo "B$m offend why=$why ms=[expr {[ms] - $t}] acc=$acc"
  zeros 300
  rep "B$m-zero"
}
if {[catch {
  phaseA
  foreach m {1 2 3 4} { phaseB $m 150 24576 }
} err]} { echo "ERR $err"; catch {zeros 200} }
echo "E ECR [read_memory 0x4000A040 32 1] PSR [read_memory 0x4000A044 32 1]"
resume
echo "RUN [stm32h7x.cpu0 curstate]"
shutdown
