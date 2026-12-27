using WMX3, Unitful

slide = LinearAxis(1; resolution=1000u"mm^-1")
table = RotaryAxis(0; commands_per_turn=131072)

@show command_value(slide, 200u"μm")
@show command_value(slide, 0.2u"mm")
@show command_value(table, 90u"°")
@show physical_position(table, 32768)
