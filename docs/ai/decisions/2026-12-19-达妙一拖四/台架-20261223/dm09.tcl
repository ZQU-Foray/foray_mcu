# 4310 一拖四：读寄存器 0x09，测停发撤力时间，临时改 0x09 再测，写回。只写 RAM，不存 Flash。
# 用法：openocd -f interface/cmsis-dap.cfg -c "transport select swd" -f target/stm32h7x.cfg -c "set M 1" -f dm09.tcl
init
halt
set R 0x4000A000
set RAM 0x4000AC00
set t0 [ms]
proc now {} { global t0; return [expr {[ms] - $t0}] }
proc s16 {v} { if {$v > 32767} { return [expr {$v - 65536}] }; return $v }
proc rd {a} { return [read_memory $a 32 1] }
set FIFO [expr {$RAM + ([rd [expr {$R + 0xA0}]] & 0xFFFC)}]
set TXB [expr {$RAM + ([rd [expr {$R + 0xC0}]] & 0xFFFC)}]
set SF [expr {$RAM + ([rd [expr {$R + 0x84}]] & 0xFFFC)}]
set SF0 [rd $SF]
echo [format "I fifo=%#x txb=%#x sf=%#x sf0=%#x gfc=%#x" $FIFO $TXB $SF $SF0 [rd [expr {$R + 0x80}]]]
# 标准过滤器 0：范围 lo–hi 进 FIFO0
proc filt {lo hi} { global SF; write_memory $SF 32 [expr {(0 << 30) | (1 << 27) | ($lo << 16) | $hi}] }
array set L {}
set REG {}
set NFB 0
proc rx {} {
  global R FIFO L REG NFB
  set s [rd [expr {$R + 0xA4}]]
  set n [expr {$s & 0x7f}]
  if {$n == 0} { return }
  set gi [expr {($s >> 8) & 0x3f}]
  set size [expr {([rd [expr {$R + 0xA0}]] >> 16) & 0x7f}]
  for {set j 0} {$j < $n} {incr j} {
    set w [read_memory [expr {$FIFO + 16 * (($gi + $j) % $size)}] 32 4]
    set id [expr {([lindex $w 0] >> 18) & 0x7ff}]
    set a [lindex $w 2]; set b [lindex $w 3]
    if {$id >= 0x301 && $id <= 0x304} {
      incr NFB
      set rpm [s16 [expr {((($a >> 16) & 0xff) << 8) | (($a >> 24) & 0xff)}]]
      set cur [s16 [expr {(($b & 0xff) << 8) | (($b >> 8) & 0xff)}]]
      set L($id) [list $rpm $cur [expr {($b >> 24) & 0xff}] [now]]
    } else {
      lappend REG [list $id $a $b]
    }
  }
  write_memory [expr {$R + 0xA8}] 32 [expr {($gi + $n - 1) % $size}]
}
proc send {id bytes} {
  global R TXB
  set s [rd [expr {$R + 0xC4}]]
  if {($s >> 21) & 1} { return 0 }
  set p [expr {($s >> 16) & 31}]
  set b [concat $bytes {0 0 0 0 0 0 0 0}]
  set w2 [expr {[lindex $b 0] | ([lindex $b 1] << 8) | ([lindex $b 2] << 16) | ([lindex $b 3] << 24)}]
  set w3 [expr {[lindex $b 4] | ([lindex $b 5] << 8) | ([lindex $b 6] << 16) | ([lindex $b 7] << 24)}]
  write_memory [expr {$TXB + 16 * $p}] 32 [list [expr {$id << 18}] [expr {[llength $bytes] << 16}] $w2 $w3]
  write_memory [expr {$R + 0xD0}] 32 [expr {1 << $p}]
  return 1
}
# 一拖四控制帧 0x3FE，低字节在前
proc cur {m v} {
  set l {}
  for {set k 1} {$k <= 4} {incr k} { set u [expr {($k == $m ? $v : 0) & 0xffff}]; lappend l [expr {$u & 0xff}] [expr {$u >> 8}] }
  send 0x3FE $l
}
proc wait {ms} { set t [ms]; while {[ms] - $t < $ms} { rx } }
# 寄存器：请求 0x7FF；应答 D0 = ESC_ID、D2 = 操作码、D3 = 寄存器，D4–D7 小端
proc reg {m op rid {val {}}} {
  global REG
  set REG {}
  if {$op == 0x33} { send 0x7FF [list $m 0 0x33 $rid] } else {
    send 0x7FF [list $m 0 $op $rid [expr {$val & 0xff}] [expr {($val >> 8) & 0xff}] [expr {($val >> 16) & 0xff}] [expr {($val >> 24) & 0xff}]]
  }
  set t [ms]
  while {[ms] - $t < 200} {
    rx
    foreach r $REG {
      set a [lindex $r 1]
      if {($a & 0xff) == $m && (($a >> 16) & 0xff) == $op && (($a >> 24) & 0xff) == $rid} {
        return [format "%#05x %#010x" [lindex $r 0] [lindex $r 2]]
      }
    }
  }
  return "none [llength $REG] frames"
}
proc regval {s} { return [expr {[lindex $s 1]}] }
# 给 m 一个小电流 hold ms，然后停发，等到状态变 13 或电流归零
proc release {m tag} {
  global L
  set id [expr {0x300 + $m}]
  set t [ms]
  while {[ms] - $t < 300} {
    cur $m 120; rx
    if {[info exists L($id)] && abs([lindex $L($id) 0]) > 3000} { break }
  }
  set on [expr {[info exists L($id)] ? $L($id) : "none"}]
  set stop [ms]
  set last ""
  while {[ms] - $stop < 4000} {
    rx
    if {![info exists L($id)]} { continue }
    set s $L($id)
    if {abs([lindex $s 0]) > 6000} { cur $m 0; echo "X $tag 转速超限，发零 [expr {[ms] - $stop}] ms"; return }
    set st [lindex $s 2]
    if {$st != $last} { echo "S $tag [expr {[ms] - $stop}] ms 转速 [lindex $s 0] 电流 [lindex $s 1] 状态 $st"; set last $st }
    if {$st == 13} { break }
  }
  echo "T $tag 给流时 $on → 停发后 [expr {[ms] - $stop}] ms 状态 [lindex $L($id) 2] 电流 [lindex $L($id) 1]"
}
# 只收 0x300+m，数 1 s 的反馈帧
proc rate {m tag} {
  global NFB
  filt [expr {0x300 + $m}] [expr {0x300 + $m}]
  wait 50
  set NFB 0
  wait 1000
  echo "F $tag 0x[format %x [expr {0x300 + $m}]] 1 s 收到 $NFB 帧"
  filt 0 0x7ff
}

if {![info exists M]} { set M 1 }
wait 1500
# 1. 读寄存器（只收 0x000–0x0FF，避开 1 kHz 反馈）
filt 0 0xff
foreach m {1 2 3} {
  foreach rid {0x07 0x08 0x09 0x0A 0x0E 0x17} { echo "G m$m [format %#04x $rid] [reg $m 0x33 $rid]" }
}
filt 0 0x7ff
foreach m {1 2 3} { rate $m "m$m 原值" }
# 2. 原值下的撤力时间
filt 0 0xff
set r [reg $M 0x33 0x09]
filt 0 0x7ff
echo "G m$M 0x09 = $r"
if {[lindex $r 0] eq "none"} { echo "E 读不到 0x09，不改"; filt 0 0x7ff; reset run; shutdown }
set orig [expr {[lindex $r 1]}]
release $M "m$M 0x09=$orig"
wait 1500
release $M "m$M 0x09=$orig 第二次"
# 3. 改成 2 倍再测
set new [expr {$orig * 2}]
wait 1500
filt 0 0xff
echo "W m$M 写 0x09=$new → [reg $M 0x55 0x09 $new]；回读 [reg $M 0x33 0x09]"
filt 0 0x7ff
rate $M "m$M 0x09=$new"
release $M "m$M 0x09=$new"
wait 1500
release $M "m$M 0x09=$new 第二次"
# 4. 写回
wait 1500
filt 0 0xff
echo "W m$M 写回 0x09=$orig → [reg $M 0x55 0x09 $orig]；回读 [reg $M 0x33 0x09]"
filt 0 0x7ff
rate $M "m$M 写回后"
echo "D done"
reset run
shutdown
