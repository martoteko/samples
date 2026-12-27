with Ada.Command_Line;
with Ada.Text_IO; use Ada.Text_IO;
with Interfaces; use Interfaces;
with WMX; use WMX;
with WMX_Checks; use WMX_Checks;

--  Dedicated idle Simulation only. Moves axis 1 and changes output byte 0.
procedure All_APIs is
   D : Device;
   Axis : constant Axis_Id := 1;
   Speed : constant Profile := (Velocity => 1_000.0, Acceleration => 10_000.0,
                                Deceleration => 10_000.0);
   Engine : Status;
   Data : States (1 .. 2);

   procedure Require (OK : Boolean; Reason : String) is
   begin
      if not OK then
         raise Program_Error with Reason;
      end if;
   end Require;

   procedure Check_IO is
      Saved : constant Byte := Read_Output_Byte (D, 0);
      Expected : constant Byte := Set_Bit (16#40#, 2, True);
   begin
      Require (Read_Input_Bit (D, 0, 0) = ((Read_Input_Byte (D, 0) and 1) /= 0), "Input");
      begin
         Write_Output_Byte (D, 0, 16#40#);
         Write_Output_Bit (D, 0, 2, True);
         delay 0.05;
         Require (Read_Output_Byte (D, 0) = Expected and then Read_Output_Bit (D, 0, 2), "Output");
      exception
         when others =>
            Write_Output_Byte (D, 0, Saved);
            raise;
      end;
      Write_Output_Byte (D, 0, Saved);
   end Check_IO;

   procedure Record_Move is
      Buffer : Samples (1 .. 100);
      Count, Total : Natural := 0;
      Lost : Boolean;
      Previous : Integer_64 := 0;
      Result : Wait_Result := Timed_Out;
   begin
      Log_Start (D, Channel => 0, Axis => Axis);
      begin
         Move_Relative (D, Axis, Distance => 200.0, Speed => Speed);
         for Poll in 1 .. 250 loop
            Result := Wait (D, Axis, Timeout => 20);
            if Result = Idle then
               Log_Stop (D);
            end if;
            for Batch in 1 .. 100 loop
               Log_Read (D, Buffer, Count, Lost);
               Require (not Lost, "Overflow");
               exit when Count = 0;
               for J in 1 .. Count loop
                  Require (Total = 0 or else Consecutive (Previous, Buffer (J).Cycle), "Missing cycle");
                  Previous := Buffer (J).Cycle;
                  Total := Total + 1;
               end loop;
            end loop;
            Require (Count = 0, "Drain limit");
            exit when Result = Idle;
         end loop;
         Require (Result = Idle and Total > 0, "Log or motion timeout");
         Put_Line (Total'Image & " consecutive samples");
      exception
         when others =>
            Log_Close (D);
            raise;
      end;
      Log_Close (D);
   end Record_Move;

   procedure Motion is
      S : Axis_Status;
      Origin : Real;
   begin
      Set_Servo (D, Axis, Enabled => True);
      delay 0.05;
      Home (D, Axis);
      Require (Wait (D, Axis) = Idle, "Home timeout");
      delay 0.02;
      Get_Status (D, (Axis, 0), Engine, Data);
      S := Data (1);
      Require (Ready (Communicating => Engine.Engine_State = 2,
                      Emergency => Engine.Emergency_Stop /= 0,
                      Idle => S.Op_State = 0, Servo => S.Servo_On = 1,
                      Alarm => S.Amp_Alarm /= 0 or S.Following_Error_Alarm /= 0
                        or S.Encoder_Delta_Overflow_Alarm /= 0,
                      Homed => S.Home_Done = 1 and S.Home_Error = 0), "Not ready");
      Origin := S.Command_Position;
      Record_Move;
      delay 0.02;
      Require (abs (Get_Axis_Status (D, Axis).Command_Position - Origin - 200.0) < 1.0E-6, "Relative");
      Jog (D, Axis, (-200.0, 10_000.0, 10_000.0));
      delay 0.03;
      Require (Get_Axis_Status (D, Axis).Command_Velocity < 0.0, "Jog");
      Stop (D, Axis);
      Require (Wait (D, Axis) = Idle, "Stop timeout");
      Move_Absolute (D, Axis, Origin, Speed);
      delay 0.01;
      Pause (D, Axis);
      delay 0.10;
      S := Get_Axis_Status (D, Axis);
      Require (S.Motion_Paused = 1 and S.Command_Velocity = 0.0, "Pause");
      Resume (D, Axis);
      Require (Wait (D, Axis) = Idle, "Resume timeout");
      delay 0.02;
      Require (abs (Get_Axis_Status (D, Axis).Command_Position - Origin) < 1.0E-6, "Absolute");
   exception
      when others =>
         begin
            Stop (D, Axis);
            Require (Wait (D, Axis) = Idle, "Cleanup timeout");
         exception
            when others => Put_Line (Standard_Error, "Could not confirm stop");
         end;
         Set_Servo (D, Axis, Enabled => False);
         raise;
   end Motion;
begin
   Put_Line ("ABI" & ABI_Version'Image & ", timeout: " & Error_Message (65616));
   Open (D, Ada.Command_Line.Argument (1));
   Get_Status (D, (Axis, 0), Engine, Data);
   Require (Engine.Engine_State /= 2, "Already communicating");
   begin
      Start_Communication (D);
      Get_Status (D, (Axis, 0), Engine, Data);
      Require (Engine.Engine_State = 2 and Engine.Emergency_Stop = 0
               and Data (1).Servo_On = 0 and Data (1).Op_State = 0, "Expected idle Simulation");
      Check_IO;
      Clear_Axis_Alarm (D, Axis);
      Clear_Amp_Alarm (D, Axis);
      Motion;
      Set_Servo (D, Axis, Enabled => False);
   exception
      when others =>
         Stop_Communication (D);
         raise;
   end;
   Stop_Communication (D);
   Close (D);
   Put_Line ("PASS");
end All_APIs;
