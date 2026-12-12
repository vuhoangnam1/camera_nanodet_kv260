## ============================================================================
## kv260_pmod.xdc - Chan Pmod J2 cua KV260 cho 2 nut nhan va LED (IP alarm_core)
##
##   Pmod J2 P1 (S1A) = H12 -> key_inc : nut TANG nguong, noi chan <-> GND (tich cuc thap)
##   Pmod J2 P3 (S2A) = E10 -> key_dec : nut GIAM nguong, noi chan <-> GND (tich cuc thap)
##   Pmod J2 P5 (S3A) = D10 -> led_out : LED qua dien tro 330 ohm xuong GND
##   Pmod J2 P9/P10 = GND, P11/P12 = 3.3 V
##
## Ten cong phai trung ten cong ngoai cua block design (create_camera_bd.tcl dat
## san key_inc / key_dec / led_out). Neu tu tao BD bang tay va Vivado dat ten
## key_inc_0 ... thi doi ten cong ngoai, hoac sua ten trong file nay.
## ============================================================================

set_property PACKAGE_PIN H12 [get_ports key_inc]
set_property IOSTANDARD LVCMOS33 [get_ports key_inc]
set_property PULLUP true [get_ports key_inc]

set_property PACKAGE_PIN E10 [get_ports key_dec]
set_property IOSTANDARD LVCMOS33 [get_ports key_dec]
set_property PULLUP true [get_ports key_dec]

set_property PACKAGE_PIN D10 [get_ports led_out]
set_property IOSTANDARD LVCMOS33 [get_ports led_out]
set_property DRIVE 4 [get_ports led_out]
set_property SLEW SLOW [get_ports led_out]

## Nut nhan khong dong bo (da qua 2 tang dong bo + chong doi 20 ms trong alarm_button),
## LED chi la tin hieu chi thi -> khong can rang buoc thoi gian
set_false_path -from [get_ports {key_inc key_dec}]
set_false_path -to [get_ports led_out]
