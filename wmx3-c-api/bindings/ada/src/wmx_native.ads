with Interfaces; use Interfaces;
with System; use System;

package WMX_Native is
   subtype I32 is Integer_32;
   subtype U32 is Unsigned_32;
   subtype Real is IEEE_Float_64;
   subtype Byte is Unsigned_8;
   function Abi_Version return U32
     with Import, Convention => C, External_Name => "wmx3c_abi_version";
   function Error_Message (Code : I32; Buffer : Address; Capacity : U32) return I32
     with Import, Convention => C, External_Name => "wmx3c_error_message";
   function Open (Sdk_Dir : Address; Flags : U32; Timeout_Ms : U32; Dest : Address) return I32
     with Import, Convention => C, External_Name => "wmx3c_open";
   function Close (Device : Address) return I32
     with Import, Convention => C, External_Name => "wmx3c_close";
   function Start_Communication (Device : Address; Timeout_Ms : U32) return I32
     with Import, Convention => C, External_Name => "wmx3c_start_communication";
   function Stop_Communication (Device : Address; Timeout_Ms : U32) return I32
     with Import, Convention => C, External_Name => "wmx3c_stop_communication";
   function Get_Status (Device : Address; Dest_Status : Address; Axes : Address; Count : U32; Dest_Axes : Address) return I32
     with Import, Convention => C, External_Name => "wmx3c_get_status";
   function Get_Axis_Status (Device : Address; Axis : U32; Dest : Address) return I32
     with Import, Convention => C, External_Name => "wmx3c_get_axis_status";
   function Set_Servo (Device : Address; Axis : U32; On : U32; Timeout_Ms : U32) return I32
     with Import, Convention => C, External_Name => "wmx3c_set_servo";
   function Clear_Axis_Alarm (Device : Address; Axis : U32) return I32
     with Import, Convention => C, External_Name => "wmx3c_clear_axis_alarm";
   function Clear_Amp_Alarm (Device : Address; Axis : U32) return I32
     with Import, Convention => C, External_Name => "wmx3c_clear_amp_alarm";
   function Home (Device : Address; Axis : U32) return I32
     with Import, Convention => C, External_Name => "wmx3c_home";
   function Move_Absolute (Device : Address; Axis : U32; Target : Real; Profile : Address) return I32
     with Import, Convention => C, External_Name => "wmx3c_move_absolute";
   function Move_Relative (Device : Address; Axis : U32; Distance : Real; Profile : Address) return I32
     with Import, Convention => C, External_Name => "wmx3c_move_relative";
   function Jog (Device : Address; Axis : U32; Profile : Address) return I32
     with Import, Convention => C, External_Name => "wmx3c_jog";
   function Pause (Device : Address; Axis : U32) return I32
     with Import, Convention => C, External_Name => "wmx3c_pause";
   function Resume (Device : Address; Axis : U32) return I32
     with Import, Convention => C, External_Name => "wmx3c_resume";
   function Stop (Device : Address; Axis : U32) return I32
     with Import, Convention => C, External_Name => "wmx3c_stop";
   function Wait (Device : Address; Axis : U32; Timeout_Ms : U32) return I32
     with Import, Convention => C, External_Name => "wmx3c_wait";
   function Read_Input_Bit (Device : Address; Offset : U32; Bit : U32; Dest : Address) return I32
     with Import, Convention => C, External_Name => "wmx3c_read_input_bit";
   function Read_Output_Bit (Device : Address; Offset : U32; Bit : U32; Dest : Address) return I32
     with Import, Convention => C, External_Name => "wmx3c_read_output_bit";
   function Write_Output_Bit (Device : Address; Offset : U32; Bit : U32; Value : Byte) return I32
     with Import, Convention => C, External_Name => "wmx3c_write_output_bit";
   function Read_Input_Byte (Device : Address; Offset : U32; Dest : Address) return I32
     with Import, Convention => C, External_Name => "wmx3c_read_input_byte";
   function Read_Output_Byte (Device : Address; Offset : U32; Dest : Address) return I32
     with Import, Convention => C, External_Name => "wmx3c_read_output_byte";
   function Write_Output_Byte (Device : Address; Offset : U32; Value : Byte) return I32
     with Import, Convention => C, External_Name => "wmx3c_write_output_byte";
   function Log_Start (Device : Address; Channel : U32; Axis : U32) return I32
     with Import, Convention => C, External_Name => "wmx3c_log_start";
   function Log_Read (Device : Address; Samples : Address; Capacity : U32; Count : Address; Overflow : Address) return I32
     with Import, Convention => C, External_Name => "wmx3c_log_read";
   function Log_Stop (Device : Address) return I32
     with Import, Convention => C, External_Name => "wmx3c_log_stop";
   function Log_Close (Device : Address) return I32
     with Import, Convention => C, External_Name => "wmx3c_log_close";
end WMX_Native;
