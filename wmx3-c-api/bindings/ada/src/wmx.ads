with Ada.Finalization;
with Ada.Task_Identification;
with Interfaces;
with System;
with WMX_Checks; use WMX_Checks;

package WMX is
   subtype U32 is Interfaces.Unsigned_32;
   subtype I32 is Interfaces.Integer_32;
   subtype Byte is Interfaces.Unsigned_8;
   subtype Real is Interfaces.IEEE_Float_64;
   type Device is limited private;
   WMX_Error : exception;

   type Profile is record
      Velocity : Real;
      Acceleration : Real;
      Deceleration : Real;
   end record with Convention => C;

   type Status is record
      Cycle : Interfaces.Integer_64;
      Cycle_Time_Ms : Real;
      Engine_State : I32;
      Emergency_Stop : U32;
   end record with Convention => C;

   type Axis_Status is record
      Command_Position : Real;
      Actual_Position : Real;
      Command_Velocity : Real;
      Actual_Velocity : Real;
      Op_State : I32;
      Detail_Op_State : I32;
      Amp_Alarm_Code : I32;
      Servo_On : U32;
      Servo_Offline : U32;
      Amp_Alarm : U32;
      Following_Error_Alarm : U32;
      Encoder_Delta_Overflow_Alarm : U32;
      Home_State : I32;
      Home_Error : I32;
      Home_Done : U32;
      In_Position : U32;
      Command_Distribution_End : U32;
      Position_Set : U32;
      Motion_Complete : U32;
      Motion_Paused : U32;
   end record with Convention => C;

   type Log_Sample is record
      Cycle : Interfaces.Integer_64;
      Command_Position : Real;
      Actual_Position : Real;
      Command_Velocity : Real;
      Actual_Velocity : Real;
      Op_State : I32;
      Detail_Op_State : I32;
   end record with Convention => C;

   type Axis_List is array (Positive range <>) of Axis_Id;
   type States is array (Positive range <>) of Axis_Status;
   type Samples is array (Positive range <>) of Log_Sample;
   type Wait_Result is (Idle, Timed_Out);

   function ABI_Version return U32;
   function Error_Message (Code : I32) return String;
   procedure Open (D : in out Device; SDK : String; Timeout : Milliseconds := 5000);
   procedure Close (D : in out Device);
   procedure Get_Status (D : Device; Axes : Axis_List; Engine : out Status; Data : out States)
     with Pre => Axes'Length = Data'Length and Axes'Length <= 128;
   function Get_Axis_Status (D : Device; Axis : Axis_Id) return Axis_Status;
   function Wait (D : Device; Axis : Axis_Id; Timeout : Milliseconds := 5000) return Wait_Result;
   procedure Log_Read (D : Device; Data : in out Samples; Count : out Natural; Overflow : out Boolean)
     with Pre => Data'Length > 0, Post => Count <= Data'Length;
   procedure Start_Communication (D : Device; Timeout : Milliseconds := 5000);
   procedure Stop_Communication (D : Device; Timeout : Milliseconds := 5000);
   procedure Set_Servo (D : Device; Axis : Axis_Id; Enabled : Boolean; Timeout : Milliseconds := 5000);
   procedure Move_Absolute (D : Device; Axis : Axis_Id; Target : Real; Speed : Profile);
   procedure Move_Relative (D : Device; Axis : Axis_Id; Distance : Real; Speed : Profile);
   procedure Jog (D : Device; Axis : Axis_Id; Speed : Profile);
   procedure Log_Start (D : Device; Channel : U32; Axis : Axis_Id);
   procedure Log_Stop (D : Device);
   procedure Log_Close (D : Device);
   procedure Clear_Axis_Alarm (D : Device; Axis : Axis_Id);
   procedure Clear_Amp_Alarm (D : Device; Axis : Axis_Id);
   procedure Home (D : Device; Axis : Axis_Id);
   procedure Pause (D : Device; Axis : Axis_Id);
   procedure Resume (D : Device; Axis : Axis_Id);
   procedure Stop (D : Device; Axis : Axis_Id);
   function Read_Input_Bit (D : Device; Offset : U32; Bit : Bit_Index) return Boolean;
   function Read_Output_Bit (D : Device; Offset : U32; Bit : Bit_Index) return Boolean;
   function Read_Input_Byte (D : Device; Offset : U32) return Byte;
   function Read_Output_Byte (D : Device; Offset : U32) return Byte;
   procedure Write_Output_Bit (D : Device; Offset : U32; Bit : Bit_Index; Enabled : Boolean);
   procedure Write_Output_Byte (D : Device; Offset : U32; Value : Byte);
private
   type Device is new Ada.Finalization.Limited_Controlled with record
      Ptr : System.Address := System.Null_Address;
      Owner : Ada.Task_Identification.Task_Id := Ada.Task_Identification.Null_Task_Id;
   end record;
   overriding procedure Finalize (D : in out Device);
end WMX;
