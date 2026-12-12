# Definitional proc to organize widgets for parameters.
proc init_gui { IPINST } {
  ipgui::add_param $IPINST -name "Component_Name"
  #Adding Page
  set Page_0 [ipgui::add_page $IPINST -name "Page 0"]
  ipgui::add_param $IPINST -name "BLINK_HZ" -parent ${Page_0}
  ipgui::add_param $IPINST -name "CLK_HZ" -parent ${Page_0}
  ipgui::add_param $IPINST -name "DEB_MS" -parent ${Page_0}
  ipgui::add_param $IPINST -name "HOLD_MS" -parent ${Page_0}
  ipgui::add_param $IPINST -name "LEARN_SHOW_MS" -parent ${Page_0}


}

proc update_PARAM_VALUE.BLINK_HZ { PARAM_VALUE.BLINK_HZ } {
	# Procedure called to update BLINK_HZ when any of the dependent parameters in the arguments change
}

proc validate_PARAM_VALUE.BLINK_HZ { PARAM_VALUE.BLINK_HZ } {
	# Procedure called to validate BLINK_HZ
	return true
}

proc update_PARAM_VALUE.CLK_HZ { PARAM_VALUE.CLK_HZ } {
	# Procedure called to update CLK_HZ when any of the dependent parameters in the arguments change
}

proc validate_PARAM_VALUE.CLK_HZ { PARAM_VALUE.CLK_HZ } {
	# Procedure called to validate CLK_HZ
	return true
}

proc update_PARAM_VALUE.DEB_MS { PARAM_VALUE.DEB_MS } {
	# Procedure called to update DEB_MS when any of the dependent parameters in the arguments change
}

proc validate_PARAM_VALUE.DEB_MS { PARAM_VALUE.DEB_MS } {
	# Procedure called to validate DEB_MS
	return true
}

proc update_PARAM_VALUE.HOLD_MS { PARAM_VALUE.HOLD_MS } {
	# Procedure called to update HOLD_MS when any of the dependent parameters in the arguments change
}

proc validate_PARAM_VALUE.HOLD_MS { PARAM_VALUE.HOLD_MS } {
	# Procedure called to validate HOLD_MS
	return true
}

proc update_PARAM_VALUE.LEARN_SHOW_MS { PARAM_VALUE.LEARN_SHOW_MS } {
	# Procedure called to update LEARN_SHOW_MS when any of the dependent parameters in the arguments change
}

proc validate_PARAM_VALUE.LEARN_SHOW_MS { PARAM_VALUE.LEARN_SHOW_MS } {
	# Procedure called to validate LEARN_SHOW_MS
	return true
}


proc update_MODELPARAM_VALUE.CLK_HZ { MODELPARAM_VALUE.CLK_HZ PARAM_VALUE.CLK_HZ } {
	# Procedure called to set VHDL generic/Verilog parameter value(s) based on TCL parameter value
	set_property value [get_property value ${PARAM_VALUE.CLK_HZ}] ${MODELPARAM_VALUE.CLK_HZ}
}

proc update_MODELPARAM_VALUE.DEB_MS { MODELPARAM_VALUE.DEB_MS PARAM_VALUE.DEB_MS } {
	# Procedure called to set VHDL generic/Verilog parameter value(s) based on TCL parameter value
	set_property value [get_property value ${PARAM_VALUE.DEB_MS}] ${MODELPARAM_VALUE.DEB_MS}
}

proc update_MODELPARAM_VALUE.HOLD_MS { MODELPARAM_VALUE.HOLD_MS PARAM_VALUE.HOLD_MS } {
	# Procedure called to set VHDL generic/Verilog parameter value(s) based on TCL parameter value
	set_property value [get_property value ${PARAM_VALUE.HOLD_MS}] ${MODELPARAM_VALUE.HOLD_MS}
}

proc update_MODELPARAM_VALUE.LEARN_SHOW_MS { MODELPARAM_VALUE.LEARN_SHOW_MS PARAM_VALUE.LEARN_SHOW_MS } {
	# Procedure called to set VHDL generic/Verilog parameter value(s) based on TCL parameter value
	set_property value [get_property value ${PARAM_VALUE.LEARN_SHOW_MS}] ${MODELPARAM_VALUE.LEARN_SHOW_MS}
}

proc update_MODELPARAM_VALUE.BLINK_HZ { MODELPARAM_VALUE.BLINK_HZ PARAM_VALUE.BLINK_HZ } {
	# Procedure called to set VHDL generic/Verilog parameter value(s) based on TCL parameter value
	set_property value [get_property value ${PARAM_VALUE.BLINK_HZ}] ${MODELPARAM_VALUE.BLINK_HZ}
}

