with WMX_Native;
with Ada.Task_Identification; use Ada.Task_Identification;

package body WMX is
   package C renames WMX_Native;
   use type I32, U32, Byte, System.Address;

   function ABI_Version return U32 is (C.Abi_Version);

   function Error_Message (Code : I32) return String is
      Text : String (1 .. 256) := (others => ASCII.NUL);
   begin
      if C.Error_Message (Code, Text'Address, Text'Length) = 0 then
         for I in Text'Range loop
            if Text (I) = ASCII.NUL then
               return Text (1 .. I - 1);
            end if;
         end loop;
      end if;
      return "Unknown WMX error";
   end Error_Message;

   procedure Check (Code : I32) is
   begin
      if Code /= 0 then
         raise WMX_Error with Code'Image & " " & Error_Message (Code);
      end if;
   end Check;

   function Handle (D : Device) return System.Address is
   begin
      if D.Ptr = System.Null_Address or else D.Owner /= Current_Task then
         raise Program_Error with "Closed device or wrong task";
      end if;
      return D.Ptr;
   end Handle;

   procedure Open (D : in out Device; SDK : String; Timeout : Milliseconds := 5000) is
      Path : constant String := SDK & ASCII.NUL;
   begin
      if D.Ptr /= System.Null_Address or ABI_Version /= 1 then
         raise Program_Error;
      end if;
      if (for some Ch of SDK => Ch = ASCII.NUL) then
         raise Constraint_Error;
      end if;
      Check (C.Open (Path'Address, 0, U32 (Timeout), D.Ptr'Address));
      D.Owner := Current_Task;
   end Open;

   procedure Close (D : in out Device) is
      Ptr : System.Address;
   begin
      if D.Ptr /= System.Null_Address then
         Ptr := Handle (D);
         D.Ptr := System.Null_Address;
         Check (C.Close (Ptr));
      end if;
   end Close;

   overriding procedure Finalize (D : in out Device) is
   begin
      Close (D);
   exception
      when WMX_Error => null;  -- Use explicit Close to observe SDK errors.
   end Finalize;

   procedure Get_Status (D : Device; Axes : Axis_List; Engine : out Status; Data : out States) is
      IDs : array (1 .. 128) of U32;
   begin
      if Axes'Length /= Data'Length or Axes'Length > IDs'Length then
         raise Constraint_Error;
      end if;
      for J in Axes'Range loop
         IDs (J - Axes'First + 1) := U32 (Axes (J));
      end loop;
      Check (C.Get_Status (Handle (D), Engine'Address, IDs'Address, Axes'Length, Data'Address));
   end Get_Status;

   function Get_Axis_Status (D : Device; Axis : Axis_Id) return Axis_Status is
      S : Axis_Status;
   begin
      Check (C.Get_Axis_Status (Handle (D), U32 (Axis), S'Address));
      return S;
   end Get_Axis_Status;

   function Wait (D : Device; Axis : Axis_Id; Timeout : Milliseconds := 5000) return Wait_Result is
      Code : constant I32 := C.Wait (Handle (D), U32 (Axis), U32 (Timeout));
   begin
      case Classify_Wait (Code) is
         when Completed => return Idle;
         when WMX_Checks.Timeout => return Timed_Out;
         when Failed => raise WMX_Error with Code'Image & " " & Error_Message (Code);
      end case;
   end Wait;

   procedure Log_Read (D : Device; Data : in out Samples; Count : out Natural; Overflow : out Boolean) is
      N, Lost : U32 := 0;
   begin
      Check (C.Log_Read (Handle (D), Data'Address, U32 (Data'Length), N'Address, Lost'Address));
      Count := Natural (N);
      Overflow := Lost /= 0;
   end Log_Read;

   procedure Start_Communication (D : Device; Timeout : Milliseconds := 5000) is
   begin
      Check (C.Start_Communication (Handle (D), U32 (Timeout)));
   end Start_Communication;

   procedure Stop_Communication (D : Device; Timeout : Milliseconds := 5000) is
   begin
      Check (C.Stop_Communication (Handle (D), U32 (Timeout)));
   end Stop_Communication;

   procedure Set_Servo (D : Device; Axis : Axis_Id; Enabled : Boolean; Timeout : Milliseconds := 5000) is
   begin
      Check (C.Set_Servo (Handle (D), U32 (Axis), Boolean'Pos (Enabled), U32 (Timeout)));
   end Set_Servo;

   procedure Move_Absolute (D : Device; Axis : Axis_Id; Target : Real; Speed : Profile) is
   begin
      Check (C.Move_Absolute (Handle (D), U32 (Axis), Target, Speed'Address));
   end Move_Absolute;

   procedure Move_Relative (D : Device; Axis : Axis_Id; Distance : Real; Speed : Profile) is
   begin
      Check (C.Move_Relative (Handle (D), U32 (Axis), Distance, Speed'Address));
   end Move_Relative;

   procedure Jog (D : Device; Axis : Axis_Id; Speed : Profile) is
   begin
      Check (C.Jog (Handle (D), U32 (Axis), Speed'Address));
   end Jog;

   procedure Log_Start (D : Device; Channel : U32; Axis : Axis_Id) is
   begin
      Check (C.Log_Start (Handle (D), Channel, U32 (Axis)));
   end Log_Start;

   procedure Log_Stop (D : Device) is
   begin
      Check (C.Log_Stop (Handle (D)));
   end Log_Stop;

   procedure Log_Close (D : Device) is
   begin
      Check (C.Log_Close (Handle (D)));
   end Log_Close;

   procedure Clear_Axis_Alarm (D : Device; Axis : Axis_Id) is
   begin
      Check (C.Clear_Axis_Alarm (Handle (D), U32 (Axis)));
   end Clear_Axis_Alarm;

   procedure Clear_Amp_Alarm (D : Device; Axis : Axis_Id) is
   begin
      Check (C.Clear_Amp_Alarm (Handle (D), U32 (Axis)));
   end Clear_Amp_Alarm;

   procedure Home (D : Device; Axis : Axis_Id) is
   begin
      Check (C.Home (Handle (D), U32 (Axis)));
   end Home;

   procedure Pause (D : Device; Axis : Axis_Id) is
   begin
      Check (C.Pause (Handle (D), U32 (Axis)));
   end Pause;

   procedure Resume (D : Device; Axis : Axis_Id) is
   begin
      Check (C.Resume (Handle (D), U32 (Axis)));
   end Resume;

   procedure Stop (D : Device; Axis : Axis_Id) is
   begin
      Check (C.Stop (Handle (D), U32 (Axis)));
   end Stop;

   function Read_Input_Bit (D : Device; Offset : U32; Bit : Bit_Index) return Boolean is
      Value : Byte := 0;
   begin
      Check (C.Read_Input_Bit (Handle (D), Offset, U32 (Bit), Value'Address));
      return Value /= 0;
   end Read_Input_Bit;

   function Read_Output_Bit (D : Device; Offset : U32; Bit : Bit_Index) return Boolean is
      Value : Byte := 0;
   begin
      Check (C.Read_Output_Bit (Handle (D), Offset, U32 (Bit), Value'Address));
      return Value /= 0;
   end Read_Output_Bit;

   function Read_Input_Byte (D : Device; Offset : U32) return Byte is
      Value : Byte := 0;
   begin
      Check (C.Read_Input_Byte (Handle (D), Offset, Value'Address));
      return Value;
   end Read_Input_Byte;

   function Read_Output_Byte (D : Device; Offset : U32) return Byte is
      Value : Byte := 0;
   begin
      Check (C.Read_Output_Byte (Handle (D), Offset, Value'Address));
      return Value;
   end Read_Output_Byte;

   procedure Write_Output_Bit (D : Device; Offset : U32; Bit : Bit_Index; Enabled : Boolean) is
   begin
      Check (C.Write_Output_Bit (Handle (D), Offset, U32 (Bit), Boolean'Pos (Enabled)));
   end Write_Output_Bit;

   procedure Write_Output_Byte (D : Device; Offset : U32; Value : Byte) is
   begin
      Check (C.Write_Output_Byte (Handle (D), Offset, Value));
   end Write_Output_Byte;
end WMX;
