init
set t0 [ms]
set stop "F:/projects/foray_mcu/build/one-to-four/rec.stop"
proc s16 {v} { if {$v > 32767} { return [expr {$v - 65536}] }; return $v }
while {[ms] - $t0 < 420000} {
  if {[file exists $stop]} { break }
  set s [read_memory 0x4000A0A4 32 1]
  set pi [expr {($s >> 16) & 0x3f}]
  set w [read_memory 0x4000AC0C 32 64]
  array unset R
  for {set j 1} {$j <= 16} {incr j} {
    set k [expr {($pi - $j + 16) % 16}]
    set h [lindex $w [expr {4 * $k}]]
    set id [expr {($h >> 18) & 0x7ff}]
    if {$id < 0x301 || $id > 0x304 || [info exists R($id)]} { continue }
    set a [lindex $w [expr {4 * $k + 2}]]
    set b [lindex $w [expr {4 * $k + 3}]]
    set ang [expr {(($a & 0xff) << 8) | (($a >> 8) & 0xff)}]
    set rpm [s16 [expr {((($a >> 16) & 0xff) << 8) | (($a >> 24) & 0xff)}]]
    set cur [s16 [expr {(($b & 0xff) << 8) | (($b >> 8) & 0xff)}]]
    set R($id) "$ang,$rpm,$cur,[expr {($b >> 24) & 0xff}]"
  }
  set line "S [expr {[ms] - $t0}]"
  foreach id [lsort [array names R]] { append line " $id:$R($id)" }
  echo $line
  sleep 5
}
echo "END [expr {[ms] - $t0}]"
shutdown
